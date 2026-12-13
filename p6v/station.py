"""Capture station (plan Step 4): the Jetson side of the registration route.

The PC drives the arm to each route pose, waits for it to settle, then asks this station for a static
capture over TCP (JSON lines, one request per connection).  The station owns the camera for as long as it
runs (nothing else may open /dev/video0 meanwhile), grabs continuously in a thread, and for a capture
tracks the cube on the next N fresh frames.  It returns the averaged pose and the scatter, and saves, per
capture, everything the cube self-calibration and the registration solve need:

    <out>[/<run>]/capture_NN.json  request metadata (pulses, phi from the PC), averaged pose, scatter,
                                per-marker mean corner pixels per eye (+ their 1-sigma), per-frame poses
    <out>[/<run>]/left_NN.png, right_NN.png   one raw frame pair (after the head's 180 deg rotation)

meta["run"] (letters, digits, _ . -; the PC sends its log name, e.g. diag_home_20261206_181639) puts a
route's captures in their own subfolder, so a later route never overwrites an earlier one's frames.

Requests:
    {"cmd": "ping"}                                   -> {"ok": true, "frames": .., "pose": "<summary>"}
    {"cmd": "capture", "index": k, "n": 30, "meta": {...}}
        -> {"ok": bool, "index": k, "n_ok": .., "T_left_target": 4x4, "sd_3d_mm": .., "sd_rot_deg": ..,
            "ids_l": [..], "ids_r": [..], "rms_px": .., "still": bool, "reason": "..", "file": ".."}
"""
import json
import re
import socket
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from .track import repeatability

PORT = 50660
RUN_NAME = re.compile(r'[A-Za-z0-9_][A-Za-z0-9_.-]{0,79}')
STILL_MM = 0.2          # a capture whose 3D scatter exceeds this was not static (arm still settling?)
MIN_OK_FRACTION = 0.8


def mean_pose(Ts):
    """Average of rigid transforms: mean translation, rotation = projection of the mean matrix onto SO(3)."""
    Ts = np.asarray(Ts, float)
    M = Ts[:, :3, :3].mean(0)
    U, _, Vt = np.linalg.svd(M)
    R = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = Ts[:, :3, 3].mean(0)
    return T


def run_dir(out, meta):
    """Folder for a capture: <out>/<meta['run']> for a valid run name, else <out> itself."""
    run = (meta or {}).get('run')
    if isinstance(run, str) and RUN_NAME.fullmatch(run) and '..' not in run:
        return Path(out) / run
    return Path(out)


def same_markers(tracker, poses, dets):
    """Poses of one static capture, all from the same markers.

    A face near the edge of detection comes and goes between frames, and the pose steps with it although nothing
    moves (2026-12-13, loop goal 16: 18 frames with two faces, 11 with one, 0.44 mm "scatter").  Markers used in
    fewer than MIN_OK_FRACTION of the good frames are left out of all of them; the most used one always stays."""
    used = [set(p.ids_l) & set(p.ids_r) for p in poses if p.ok]
    if not used or all(u == used[0] for u in used):
        return poses
    count = {i: sum(i in u for u in used) for i in set().union(*used)}
    if not count:
        return poses
    keep = {i for i, c in count.items() if c >= MIN_OK_FRACTION * len(used)} or {max(sorted(count), key=count.get)}
    out = [tracker.estimate(None, None, dets=tuple({i: c for i, c in d.items() if i in keep} for d in pair))
           for pair in dets]
    return out if sum(p.ok for p in out) >= MIN_OK_FRACTION * len(poses) else poses


def static_result(poses, dets, n_wanted):
    """Combine per-frame CubePose results and detections into one capture result (no I/O)."""
    ok = [(p, d) for p, d in zip(poses, dets) if p.ok]
    res = dict(n=len(poses), n_ok=len(ok), ok=False)
    if len(ok) < max(2, int(MIN_OK_FRACTION * n_wanted)):
        reasons = sorted({p.reason for p in poses if not p.ok and p.reason})
        res['reason'] = f'only {len(ok)} of {len(poses)} frames gave a pose' + (f' ({"; ".join(reasons)})' if reasons else '')
        return res
    rep = repeatability([p for p, _ in ok])
    T = mean_pose([p.T_left_target for p, _ in ok])
    # Marker sets can change frame to frame; corner means use each marker over the frames that saw it.
    corners = {}
    for eye, k in (('left', 0), ('right', 1)):
        acc = {}
        for _, d in ok:
            for i, c in d[k].items():
                acc.setdefault(int(i), []).append(np.asarray(c, float))
        corners[eye] = {str(i): dict(n=len(v), mean_px=np.mean(v, 0).round(4).tolist(),
                                     sd_px=float(np.std(v, 0, ddof=1).max()) if len(v) > 1 else None)
                        for i, v in sorted(acc.items())}
    still = rep['sd_3d_mm'] <= STILL_MM
    res.update(ok=still, still=still, T_left_target=T.tolist(), sd_3d_mm=rep['sd_3d_mm'],
               sd_rot_deg=rep['sd_rot_deg'], sd_mm=rep['sd_mm'],
               ids_l=sorted({i for p, _ in ok for i in p.ids_l}), ids_r=sorted({i for p, _ in ok for i in p.ids_r}),
               rms_px=float(np.mean([p.rms_px for p, _ in ok])), corners=corners,
               frames=[dict(T_left_target=p.T_left_target.tolist(), rms_px=p.rms_px, ids_l=p.ids_l, ids_r=p.ids_r)
                       for p, _ in ok])
    if not still:
        res['reason'] = f'not static: 3D scatter {rep["sd_3d_mm"]:.3f} mm > {STILL_MM} mm'
    return res


class Station:
    """Camera grabber + tracker + request handler.  `source` has read() -> (left, right, t) and close()."""

    def __init__(self, source, tracker, out_dir, printer=print):
        self.source, self.tracker, self.out = source, tracker, Path(out_dir)
        self.out.mkdir(parents=True, exist_ok=True)
        self.print = printer
        self.cond = threading.Condition()
        self.frame, self.seq, self.error = None, 0, None
        self.running = True
        self.lock = threading.Lock()            # one capture at a time
        self.thread = threading.Thread(target=self._grab, name='grab', daemon=True)
        self.thread.start()

    def _grab(self):
        while self.running:
            try:
                left, right, t = self.source.read()
            except StopIteration:
                with self.cond:
                    self.error = 'source ended'
                    self.cond.notify_all()
                return
            except Exception as exc:              # camera hiccup: reopen if possible, keep going
                with self.cond:
                    self.error = repr(exc)
                if hasattr(self.source, 'reopen'):
                    time.sleep(.5)
                    try:
                        self.source.reopen()
                    except Exception:
                        pass
                continue
            with self.cond:
                self.frame, self.error = (left, right, t), None
                self.seq += 1
                self.cond.notify_all()

    def next_frame(self, after, timeout=5.0):
        with self.cond:
            if not self.cond.wait_for(lambda: self.seq > after or not self.running or
                                      (self.error == 'source ended'), timeout):
                raise TimeoutError(f'no camera frame in {timeout} s ({self.error})')
            if self.seq <= after:
                raise RuntimeError(self.error or 'stopped')
            return self.seq, self.frame

    def close(self):
        self.running = False
        with self.cond:
            self.cond.notify_all()
        self.thread.join(timeout=3)
        self.source.close()

    # ------------------------------------------------------------ requests
    def ping(self):
        seq, (left, right, _) = self.next_frame(self.seq)
        pose = self.tracker.estimate(left, right)
        return dict(ok=True, frames=seq, pose=pose.summary(), cube_ok=pose.ok)

    def capture(self, index, n=30, meta=None):
        with self.lock:
            t0 = time.time()
            seq = self.seq
            poses, dets, first = [], [], None
            while len(poses) < n:
                seq, (left, right, t) = self.next_frame(seq)
                if first is None:
                    first = (left, right)
                d = self.tracker.detect_next(left, right, restart=not poses)
                poses.append(self.tracker.estimate(left, right, dets=d))
                dets.append(d)
            res = static_result(same_markers(self.tracker, poses, dets), dets, n)
            res.update(index=index, seconds=round(time.time() - t0, 2), meta=meta or {},
                       created=time.strftime('%Y-%m-%d %H:%M:%S'))
            name = f'capture_{index:02d}'
            out = run_dir(self.out, meta)
            out.mkdir(parents=True, exist_ok=True)
            cv2.imwrite(str(out / f'left_{index:02d}.png'), first[0])
            cv2.imwrite(str(out / f'right_{index:02d}.png'), first[1])
            (out / f'{name}.json').write_text(json.dumps(res, indent=1))
            res['file'] = str(out / f'{name}.json')
            self.print(f'capture {index}: ' + (f"ok, {res['n_ok']}/{n} frames, scatter {res['sd_3d_mm']:.3f} mm, "
                                               f"markers L{res['ids_l']} R{res['ids_r']}, {res['seconds']} s"
                                               if res['ok'] else f"FAILED: {res.get('reason')}"))
            return res

    def handle(self, req):
        cmd = req.get('cmd')
        if cmd == 'ping':
            return self.ping()
        if cmd == 'capture':
            n = int(req.get('n', 30))
            if not 2 <= n <= 300:
                return dict(ok=False, reason='n must be 2..300')
            return self.capture(int(req['index']), n, req.get('meta'))
        return dict(ok=False, reason=f'unknown cmd {cmd!r}')

    def serve(self, host='0.0.0.0', port=PORT, stop=None):
        """Blocking server loop; one request per connection.  `stop` is an optional threading.Event."""
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((host, port))
        srv.listen(2)
        srv.settimeout(.5)
        self.port = srv.getsockname()[1]
        self.print(f'capture station listening on {host}:{self.port}, saving to {self.out}')
        try:
            while self.running and not (stop is not None and stop.is_set()):
                try:
                    conn, addr = srv.accept()
                except socket.timeout:
                    continue
                with conn:
                    conn.settimeout(60)
                    try:
                        line = conn.makefile('r', encoding='utf-8').readline()
                        req = json.loads(line)
                        reply = self.handle(req)
                    except Exception as exc:
                        reply = dict(ok=False, reason=f'station error: {exc!r}')
                    # the reply's per-frame list stays on the Jetson (file); the PC gets the summary
                    reply = {k: v for k, v in reply.items() if k != 'frames'}
                    try:
                        conn.sendall((json.dumps(reply) + '\n').encode())
                    except OSError:
                        pass
        finally:
            srv.close()


def request(host, req, port=PORT, timeout=60.0):
    """One request to a station: returns the reply dict (raises OSError / TimeoutError / ValueError)."""
    with socket.create_connection((host, port), timeout=timeout) as s:
        s.sendall((json.dumps(req) + '\n').encode())
        line = s.makefile('r', encoding='utf-8').readline()
    if not line:
        raise ConnectionError('station closed the connection without a reply')
    return json.loads(line)
