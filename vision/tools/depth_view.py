#!/usr/bin/env python3
"""Live stereo depth, and its accuracy check against a flat board (plan Step 7).  Runs on the Jetson.

    python3 tools/depth_view.py                       # then open http://<jetson>:8080 (run_depth_view.bat does both)
    python3 tools/depth_view.py --folder ~/parol6/data/calib_2026-12-05_2127      # saved left_/right_ pictures, no camera

Hold or prop up the calibration board (or the printed depth target, --board configs/depth_target_letter.json) in view of
both eyes.  While it is still, its printed corners give its true position, and the depth picture is compared with that
plane.  Readings are grouped by distance; the page and the console show error against the predicted curve
z^2 / (f b) x 0.25 px.  Readings and one picture pair per group go to ~/parol6/data/depth_<date>_<time>.
Nothing else may use the camera meanwhile.
"""
import argparse
import json
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from p6v import depth  # noqa: E402
from p6v.board import BoardSpec, Detector  # noqa: E402
from p6v.capture import CameraSource, FolderSource  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
STEP_M = .1                 # readings are grouped by distance in steps of this
PER_GROUP = 40
STILL_M = .001              # the board moved less than this since the frame before
PAGE = """<!DOCTYPE html><meta charset="utf-8"><title>Stereo depth</title>
<style>body{background:#1b1b1b;color:#ddd;font:15px system-ui,sans-serif;margin:12px}img{max-width:100%}
pre{font:15px ui-monospace,monospace}</style>
<p id="s"></p><img src="/stream.mjpg" alt="left camera and depth"><pre id="t"></pre>
<script>function p(){fetch('/state.json').then(r=>r.json()).then(s=>{document.getElementById('s').textContent=s.status;
document.getElementById('t').textContent=s.table}).catch(()=>{document.getElementById('s').textContent='Viewer stopped.'})
.finally(()=>setTimeout(p,500))}p()</script>"""


class Check:
    """Collects board readings by distance."""

    def __init__(self, cal, spec, sd, out=None, still=True):
        self.cal, self.spec, self.sd, self.out, self.still = cal, spec, sd, out, still
        self.det, self.groups, self.last = Detector(spec), {}, None

    def add(self, left, right, z):
        """(reading or None, text)"""
        b = depth.board_plane(self.cal, self.spec, self.det.detect(left), self.det.detect(right))
        if b is None:
            self.last = None
            return None, 'board not seen by both eyes'
        T, fit, one_eye = b
        r = depth.board_check(self.sd, self.spec, T, z)
        if r is None:
            return None, 'board partly out of view'
        r.update(corner_fit_m=fit, one_eye_minus_stereo_m=one_eye)
        moved = None if self.last is None else np.linalg.norm(T[:3, 3] - self.last)
        self.last = T[:3, 3]
        if self.still and (moved is None or moved > STILL_M):
            return r, 'hold the board still'
        g = self.groups.setdefault(round(r['distance_m'] / STEP_M), [])
        if len(g) >= PER_GROUP:
            return r, 'this distance is done: move the board'
        if not g and self.out is not None:
            for n, i in (('left', left), ('right', right)):
                cv2.imwrite(str(self.out / f"{n}_{round(100 * r['distance_m']):03d}cm.png"), i)
        g.append(r)
        return r, f'measuring, {len(g)} of {PER_GROUP}'

    def rows(self):
        for k, g in sorted(self.groups.items()):
            m = lambda key: float(np.mean([r[key] for r in g]))
            rms = float(np.sqrt(np.mean([r['rms_m'] ** 2 for r in g])))
            yield dict(n=len(g), distance_m=m('distance_m'), bias_mm=1000 * m('bias_m'), rms_mm=1000 * rms,
                       predicted_mm=1000 * m('predicted_m'), rms_px=float(np.sqrt(np.mean([r['rms_px'] ** 2 for r in g]))),
                       known=m('known'), wrong=m('wrong'), one_eye_mm=1000 * m('one_eye_minus_stereo_m'),
                       ok=rms <= m('predicted_m'))

    def table(self):
        head = 'distance   n   bias mm   error mm  predicted mm  error px  known  wrong   one eye - stereo mm\n'
        return head + '\n'.join(
            f"{r['distance_m']:6.2f} m {r['n']:4d} {r['bias_mm']:9.2f} {r['rms_mm']:10.2f} {r['predicted_mm']:13.2f} "
            f"{r['rms_px']:9.2f} {100 * r['known']:5.0f}% {100 * r['wrong']:5.1f}% {r['one_eye_mm']:12.2f}      "
            f"{'ok' if r['ok'] else 'OVER'}" for r in self.rows())

    def save(self):
        if self.out is not None and self.groups:
            readings = [{k: v for k, v in r.items() if k != 'outline'} for _, g in sorted(self.groups.items()) for r in g]
            (self.out / 'depth_check.json').write_text(json.dumps(dict(rows=list(self.rows()), readings=readings), indent=1))


def picture(grey, z, reading):
    a, b = cv2.cvtColor(grey, cv2.COLOR_GRAY2BGR), depth.colors(z)
    if reading:
        for i in (a, b):
            cv2.polylines(i, [np.round(reading['outline']).astype(np.int32)], True, (255, 255, 255), 1, cv2.LINE_AA)
    h, w = z.shape
    mid = z[h // 2 - 5:h // 2 + 6, w // 2 - 5:w // 2 + 6]
    mid = mid[mid > 0]
    cv2.drawMarker(b, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 14, 1)
    cv2.putText(b, f'{np.median(mid):.3f} m' if len(mid) > 20 else 'unknown', (w // 2 + 12, h // 2 - 8),
                cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 2, cv2.LINE_AA)
    return np.hstack([a, b])


class Server:
    """Latest picture and text, served over http."""

    def __init__(self, port):
        self.jpg, self.status, self.table, self.running = None, 'starting', '', True
        outer = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def send(self, body, ctype):
                self.send_response(200)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(body)))
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(body)

            def do_GET(self):
                if self.path == '/':
                    return self.send(PAGE.encode(), 'text/html; charset=utf-8')
                if self.path == '/state.json':
                    return self.send(json.dumps(dict(status=outer.status, table=outer.table)).encode(), 'application/json')
                if self.path != '/stream.mjpg':
                    return self.send_error(404)
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.end_headers()
                sent = None
                try:
                    while outer.running:
                        j = outer.jpg
                        if j is not None and j is not sent:
                            self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                             + str(len(j)).encode() + b'\r\n\r\n' + j + b'\r\n')
                            sent = j
                        time.sleep(.03)
                except OSError:
                    pass

        self.http = ThreadingHTTPServer(('0.0.0.0', port), Handler)
        self.http.daemon_threads = True
        threading.Thread(target=self.http.serve_forever, daemon=True).start()

    def close(self):
        self.running = False
        self.http.shutdown()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--camera', default='/dev/video0')
    ap.add_argument('--rotate', type=int, choices=[0, 180], default=180)
    ap.add_argument('--folder', help='saved left_*/right_* pictures instead of the camera')
    ap.add_argument('--board', default=str(ROOT / 'configs' / 'board.json'))
    ap.add_argument('--calib', default=str(ROOT / 'configs' / 'stereo_calibration.json'))
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--max-seconds', type=float, default=0)
    ap.add_argument('--speed', type=int, default=0, metavar='N', help='only time depth on N live frames, then quit')
    a = ap.parse_args()
    cal, spec = json.loads(Path(a.calib).read_text()), BoardSpec.load(a.board)
    if not spec.verified:
        print(f'WARNING: {a.board} is not verified: measure a printed square and enter square_m.', flush=True)
    sd = depth.StereoDepth(cal)
    if a.folder:
        check, src = Check(cal, spec, sd, still=False), FolderSource(Path(a.folder).expanduser())
        try:
            while True:
                left, right, _ = src.read()
                check.add(left, right, sd.run(left, right)[0])
        except StopIteration:
            pass
        print(check.table())
        sys.exit(0 if check.groups and all(r['ok'] for r in check.rows()) else 1)
    src = CameraSource(a.camera, layout='side_by_side', rotate=a.rotate)
    if a.speed:
        ms, t0 = [], 0
        try:
            for k in range(a.speed + 20):
                left, right, _ = src.read()
                t0 = t0 if k != 20 else time.monotonic()
                t = time.perf_counter()
                sd.run(left, right)
                ms.append(1000 * (time.perf_counter() - t))
            print(f'{a.speed} frames, {a.speed / (time.monotonic() - t0):.1f}/s; depth median {np.median(ms[20:]):.1f}, '
                  f'p95 {np.percentile(ms[20:], 95):.1f}, worst {max(ms[20:]):.1f} ms')
        finally:
            src.close()
        return
    out = Path.home() / 'parol6' / 'data' / f"depth_{time.strftime('%Y-%m-%d_%H%M%S')}"
    out.mkdir(parents=True)
    check, server, t0, said = Check(cal, spec, sd, out), Server(a.port), time.time(), 0
    print(f'Depth view on http://<jetson>:{a.port}, readings to {out}.  Ctrl+C stops.', flush=True)
    try:
        while not a.max_seconds or time.time() - t0 < a.max_seconds:
            left, right, _ = src.read()
            t = time.perf_counter()
            z, grey = sd.run(left, right)
            ms = 1000 * (time.perf_counter() - t)
            reading, text = check.add(left, right, z)
            ok, jpg = cv2.imencode('.jpg', picture(grey, z, reading), [cv2.IMWRITE_JPEG_QUALITY, 85])
            server.jpg, server.table = jpg.tobytes(), check.table() if check.groups else ''
            server.status = f'Depth {ms:.0f} ms.  Board: {text}' + (f" at {reading['distance_m']:.2f} m" if reading else '')
            n = sum(map(len, check.groups.values()))
            if n - said >= PER_GROUP:
                said = n
                print(check.table(), flush=True)
                check.save()
    except KeyboardInterrupt:
        pass
    finally:
        server.close()
        src.close()
        check.save()
        print(check.table(), flush=True)


if __name__ == '__main__':
    main()
