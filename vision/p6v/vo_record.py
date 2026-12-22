"""Visual odometry recorder (plan Step 8): the Jetson side of `register vo_route` with the head on the wrist.

Records the stereo camera continuously while the arm runs a route, and marks the route's still stops. It
speaks the capture station's protocol (p6v/station.py: TCP port 50660, one JSON line per connection), so the
PC's arm session drives it with the same `register` / `capture` commands:

    {"cmd": "ping"}                     -> {"ok": true, "frames": n, "pose": "<recording summary>", ...}
    {"cmd": "capture", "index": k, "n": 30, "meta": {...}}
        -> {"ok": still, "index": k, "frame": seq, "still": bool, "motion": grey levels, "text": "..", "file": ".."}

A mark is taken on the Jetson's own clock (frame numbers in the recording), so the PC and Jetson clocks need no
syncing: the PC sends the arm's pose (pulses, phi) in meta, and the mark ties it to the frames recorded at that
moment. `ok` is false if the image was still moving (the arm not settled), so the session retries once.

Frames are written only while recording is on: {"cmd": "record", "on": true, "meta": {"run": ..}} starts it
(the arm session sends it when a route starts) and {"cmd": "record", "on": false} ends it (route done, stopped or
refused). Each recording goes in the run's subfolder; a recorder made with always=True writes from the start
into the output folder itself (standalone use). Marks work whether or not frames are being written.

Output folder (default ~/parol6/data/vo_<date>_<time>/), frames in <out>/<run>/ (or <out> with always=True):
    frames.bin       every frame pair while recording, raw 8-bit: left then right, each H x W (after --scale)
    frames.csv       seq (the recorder's frame counter, as in marks), t_wall (s, time.time), t_driver (s, camera driver clock), dropped_before (pairs the
                     writer could not keep up with, normally 0), exposure and gain (the camera's exposure units and
                     analogue_gain in effect for that frame, p6v/exposure.py; blank without an exposure loop)
    marks.jsonl      one line per mark: index, frame seq (the recording's frame at the still moment), the
                     frames used, motion, meta from the PC (pulses, phi, route, run, t)
    mark_NN_left.png / mark_NN_right.png   full-size pair at each mark (run subfolder if meta['run'] is set)
    record.json      settings: camera, rotate, scale, frame size, calibration file, start/stop time, run
"""
import csv
import json
import queue
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from .station import PORT, run_dir   # noqa: F401  (PORT re-exported for the tool)

STILL_MOTION = 1.5     # mean |difference| between consecutive frames (grey levels, half size) above this = moving
WRITE_QUEUE = 120      # frame pairs buffered for the writer (~2.4 s at 50/s) before frames are dropped


def motion(a, b):
    """Mean absolute difference of two equal-size grey frames, after a 2x box blur (sensor noise down)."""
    a = cv2.blur(a, (3, 3)).astype(np.int16)
    b = cv2.blur(b, (3, 3)).astype(np.int16)
    return float(np.abs(a - b).mean())


class Recorder:
    """Grab thread + writer thread + request handler. `source` has read() -> (left, right, t) and close()."""

    def __init__(self, source, out_dir, scale=0.5, printer=print, settings=None, always=False, exposure=None):
        if not 0.1 <= scale <= 1.0:
            raise ValueError('scale must be in 0.1..1')
        self.source, self.out, self.scale, self.print = source, Path(out_dir), scale, printer
        self.out.mkdir(parents=True, exist_ok=True)
        self.cond = threading.Condition()
        self.frame, self.small, self.seq, self.error = None, None, 0, None
        self.dropped, self.written, self.shape = 0, 0, None
        self.running = True
        self.lock = threading.Lock()                # one mark at a time
        self.rec_lock = threading.Lock()            # record on/off
        self.q = queue.Queue(maxsize=WRITE_QUEUE)
        self.settings = dict(settings or {}, scale=scale)
        self.rec_dir = None                         # folder being written, None = not recording
        self.bin = self.csv_f = self.csv = None     # writer thread's files
        self.marks = open(self.out / 'marks.jsonl', 'a')
        self.exposure = exposure                    # p6v.exposure.ExposureLoop or None
        self.hold_exposure = False                  # a mark is being taken: settings frozen
        self.writer = threading.Thread(target=self._write, name='write', daemon=True)
        self.grabber = threading.Thread(target=self._grab, name='grab', daemon=True)
        self.writer.start()
        self.grabber.start()
        if always:
            self.record(True)

    # ------------------------------------------------------------ threads
    def _grab(self):
        pending_drop = 0
        while self.running:
            try:
                left, right, t = self.source.read()
            except StopIteration:
                with self.cond:
                    self.error = 'source ended'
                    self.cond.notify_all()
                return
            except Exception as exc:                # camera hiccup: reopen if possible, keep going
                with self.cond:
                    self.error = repr(exc)
                if hasattr(self.source, 'reopen'):
                    time.sleep(.5)
                    try:
                        self.source.reopen()
                    except Exception:
                        pass
                    if self.exposure is not None:
                        self.exposure.restart()
                continue
            t_drv = float(getattr(self.source, 't_driver', 0.0) or 0.0)
            if self.scale != 1.0:
                sl = cv2.resize(left, None, fx=self.scale, fy=self.scale, interpolation=cv2.INTER_AREA)
                sr = cv2.resize(right, None, fx=self.scale, fy=self.scale, interpolation=cv2.INTER_AREA)
            else:
                sl, sr = left, right
            with self.cond:
                self.seq += 1
                seq = self.seq
            setting = ('', '')
            if self.exposure is not None:
                try:
                    self.exposure.ae.hold = self.hold_exposure
                    self.exposure.frame(seq, sl)
                    setting = self.exposure.setting(seq)
                except Exception as exc:
                    self.error = f'exposure: {exc!r}'
            with self.cond:
                self.frame, self.small, self.error = (left, right, t), (sl, sr), None
                self.cond.notify_all()
            if self.rec_dir is None:
                pending_drop = 0
                continue
            try:
                self.q.put_nowait(('frame', seq, t, t_drv, pending_drop, sl, sr, setting))
                pending_drop = 0
            except queue.Full:
                pending_drop += 1
                self.dropped += 1

    def _write(self):
        while True:
            item = self.q.get()
            if item is None:
                self._close_files()
                return
            if item[0] == 'open':
                self._close_files()
                d = self.write_dir = item[1]
                self.bin = open(d / 'frames.bin', 'ab')
                self.csv_f = open(d / 'frames.csv', 'a', newline='')
                self.csv = csv.writer(self.csv_f)
                if self.csv_f.tell() == 0:
                    self.csv.writerow(['seq', 't_wall', 't_driver', 'dropped_before', 'exposure', 'gain'])
                self.shape = None
                continue
            if item[0] == 'close':
                self._close_files()
                item[1].set()
                continue
            _, seq, t, t_drv, drop, sl, sr, setting = item
            if self.bin is None:
                continue
            if self.shape is None:
                self.shape = sl.shape
                self.settings.update(height=int(sl.shape[0]), width=int(sl.shape[1]))
                self.write_dir.joinpath('record.json').write_text(json.dumps(self.settings, indent=1))
            self.bin.write(np.ascontiguousarray(sl).tobytes())
            self.bin.write(np.ascontiguousarray(sr).tobytes())
            self.csv.writerow([seq, f'{t:.6f}', f'{t_drv:.6f}', drop, *setting])
            self.written += 1
            if self.written % 50 == 0:
                self.bin.flush()
                self.csv_f.flush()

    def _close_files(self):
        for f in (self.bin, self.csv_f):
            if f is not None:
                f.close()
        self.bin = self.csv_f = self.csv = None

    def record(self, on, meta=None):
        """Start (on) or stop writing frames. Start: into run_dir(out, meta), i.e. <out>/<run>/ for a run name, else
        <out>. Stop waits until the queued frames are on disk. Returns a dict for the reply."""
        with self.rec_lock:
            if on:
                d = run_dir(self.out, meta)
                if self.rec_dir is not None and d != self.rec_dir:
                    self._stop_locked()
                if self.rec_dir == d:
                    return dict(ok=True, recording=True, folder=str(d), text=f'already recording to {d}')
                d.mkdir(parents=True, exist_ok=True)
                self.settings.update(started=time.strftime('%Y-%m-%d %H:%M:%S'), stopped=None,
                                     run=(meta or {}).get('run'), first_seq=self.seq + 1)
                self.q.put(('open', d))
                self.rec_dir, self.rec_written0 = d, self.written
                self.print(f'recording to {d}')
                return dict(ok=True, recording=True, folder=str(d), text=f'recording to {d}')
            if self.rec_dir is None:
                return dict(ok=True, recording=False, text='not recording')
            return self._stop_locked()

    def _stop_locked(self):
        d = self.rec_dir
        self.rec_dir = None
        done = threading.Event()
        self.q.put(('close', done))
        done.wait(timeout=60)
        n = self.written - self.rec_written0
        self.settings.update(stopped=time.strftime('%Y-%m-%d %H:%M:%S'), last_seq=self.seq)
        if self.shape is not None or (d / 'record.json').exists():
            (d / 'record.json').write_text(json.dumps(self.settings, indent=1))
        text = f'stopped recording: {n} pairs in {d} ({self.dropped} dropped this session)'
        self.print(text)
        return dict(ok=True, recording=False, folder=str(d), pairs=n, dropped=self.dropped, text=text)

    def next_frame(self, after, timeout=5.0):
        with self.cond:
            if not self.cond.wait_for(lambda: self.seq > after or not self.running or
                                      self.error == 'source ended', timeout):
                raise TimeoutError(f'no camera frame in {timeout} s ({self.error})')
            if self.seq <= after:
                raise RuntimeError(self.error or 'stopped')
            return self.seq, self.frame, self.small

    def close(self):
        self.running = False
        with self.cond:
            self.cond.notify_all()
        self.grabber.join(timeout=3)
        if self.exposure is not None:
            self.exposure.close()
        with self.rec_lock:
            if self.rec_dir is not None:
                self._stop_locked()
        self.q.put(None)
        self.writer.join(timeout=30)
        self.marks.close()
        self.source.close()

    # ------------------------------------------------------------ requests
    def summary(self):
        where = f'recording to {self.rec_dir}' if self.rec_dir is not None else 'idle (not writing)'
        exp = f'; {self.exposure.text()}' if self.exposure is not None else ''
        return (f'{where}; {self.seq} frames seen, {self.written} written, {self.dropped} dropped, '
                f'{self.scale:g} size, marks in {self.out}{exp}')

    def ping(self):
        seq, _, _ = self.next_frame(self.seq)
        return dict(ok=True, frames=seq, written=self.written, dropped=self.dropped, pose=self.summary(),
                    recording=str(self.rec_dir) if self.rec_dir is not None else None, folder=str(self.out),
                    record_cmd=True)

    def capture(self, index, n=30, meta=None):
        """Mark a still stop: the next n frames; ok if their frame-to-frame motion is below STILL_MOTION."""
        with self.lock:
            t0 = time.time()
            self.hold_exposure = True               # no setting change between the frames compared
            try:
                return self._capture(index, n, meta, t0)
            finally:
                self.hold_exposure = False

    def _capture(self, index, n, meta, t0):
        seq, (left, right, t), (sl, _) = self.next_frame(self.seq)
        for _ in range(10):                     # a setting sent just before the hold: wait until it shows
            if self.exposure is None or self.exposure.wait_settled(seq):
                break
            seq, (left, right, t), (sl, _) = self.next_frame(seq)
        first, moves, prev = seq, [], sl
        full = (left, right)
        for _ in range(max(1, n - 1)):
            seq, _, (sl, _) = self.next_frame(seq)
            moves.append(motion(prev, sl))
            prev = sl
        m = float(np.median(moves)) if moves else 0.0
        still = m <= STILL_MOTION
        out = run_dir(self.out, meta)
        out.mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(out / f'mark_{index:02d}_left.png'), full[0])
        cv2.imwrite(str(out / f'mark_{index:02d}_right.png'), full[1])
        mid = (first + seq) // 2
        rec = dict(index=index, frame=mid, frames=[first, seq], t_wall=t, motion=round(m, 3),
                   motion_max=round(max(moves), 3) if moves else 0.0, still=still, meta=meta or {},
                   created=time.strftime('%Y-%m-%d %H:%M:%S'), seconds=round(time.time() - t0, 2))
        self.marks.write(json.dumps(rec) + '\n')
        self.marks.flush()
        text = (f'mark at frame {mid} ({first}..{seq}), motion {m:.2f} grey levels'
                + ('' if still else f' > {STILL_MOTION}: still moving'))
        self.print(f'mark {index}: {text}')
        res = dict(ok=still, index=index, frame=mid, still=still, motion=rec['motion'], text=text,
                   file=str(self.out / 'marks.jsonl'), seconds=rec['seconds'])
        if not still:
            res['reason'] = text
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
        if cmd == 'record':
            return self.record(bool(req.get('on')), req.get('meta'))
        return dict(ok=False, reason=f'unknown cmd {cmd!r}')

    def serve(self, host='0.0.0.0', port=PORT, stop=None):
        """Blocking server loop, same wire format as p6v.station.Station.serve."""
        from .station import Station
        Station.serve(self, host, port, stop)


def read_frames(folder, start=0, count=None):
    """Recorded pairs back: yields (seq, t_wall, left, right) from frames.bin / frames.csv / record.json."""
    folder = Path(folder)
    rec = json.loads((folder / 'record.json').read_text())
    h, w = rec['height'], rec['width']
    with open(folder / 'frames.csv', newline='') as f:
        rows = list(csv.DictReader(f))
    size = h * w
    with open(folder / 'frames.bin', 'rb') as f:
        f.seek(2 * size * start)
        for row in rows[start:None if count is None else start + count]:
            buf = f.read(2 * size)
            if len(buf) < 2 * size:
                return
            a = np.frombuffer(buf, np.uint8)
            yield int(row['seq']), float(row['t_wall']), a[:size].reshape(h, w), a[size:].reshape(h, w)


def read_settings(folder):
    """Exposure units and analogue gain per frame seq from frames.csv ({} for recordings without them)."""
    out = {}
    with open(Path(folder) / 'frames.csv', newline='') as f:
        for row in csv.DictReader(f):
            if row.get('exposure'):
                out[int(row['seq'])] = (int(row['exposure']), int(row['gain']))
    return out
