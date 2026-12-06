"""Live view of both eyes with a focus score per eye, for setting the M12 lenses.

On the Jetson's own monitor (from a terminal on its desktop):
  python3 tools/focus_view.py --window             # or ~/parol6/parol6-generic/run_focus_view.sh
  keys: r reset peaks   [ ] exposure down/up   1 2 3 ROI small/medium/large   q or Esc quit
In a browser on the PC instead (the cameras stay on the Jetson):
  python3 tools/focus_view.py                      # B0266 side-by-side on /dev/video0
  then open http://192.168.1.98:8080 in a browser on the PC  (run_focus_view.bat does both)
The web page is served in --window mode too.
Dry run without cameras (any machine): python tools/focus_view.py --demo, open http://localhost:8080

Focusing: point the head at a detailed, high-contrast target (the ChArUco board) at the working
distance (~0.6 m), under steady light.  Set the exposure so 'sat' stays near 0 %.  Turn one lens
slowly: the score rises, peaks and falls; go back to the peak (the bar turns green at >= 97 % of
the best seen).  'Reset peaks' after moving the target or changing exposure.  Do the other eye,
then lock both lenses.  Scores compare the same scene only: they are not comparable between eyes.

Stdlib + OpenCV + numpy only (JetPack's system OpenCV on the Jetson). Ctrl+C stops.
"""
import argparse
import json
import re
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from p6v.focus import PeakTracker, compose, focus_score, saturation  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
DEFAULT_CAMERA = ('v4l2src device=/dev/video0 ! video/x-raw,format=GRAY8,width=2560,height=800,framerate=50/1 '
                  '! appsink drop=true max-buffers=2')

PAGE = """<!DOCTYPE html>
<html><head><meta charset="utf-8"><title>Stereo focus</title>
<style>
 body{background:#1b1b1b;color:#ddd;font:14px system-ui,sans-serif;margin:12px}
 img{max-width:100%;border:1px solid #444}
 .row{display:flex;gap:24px;align-items:center;flex-wrap:wrap;margin:8px 0}
 .eye{font:600 28px ui-monospace,monospace} .ok{color:#3c3} .near{color:#fc3} .far{color:#f55}
 button,input,select{font:14px system-ui;padding:4px 8px}
</style></head><body>
<div class="row"><span class="eye" id="L">L --</span><span class="eye" id="R">R --</span>
 <span id="fps"></span></div>
<img src="/stream.mjpg" alt="live view">
<div class="row">
 <button onclick="get('/reset')">Reset peaks</button>
 <label>ROI <select onchange="get('/set?roi='+this.value)">
  <option value="0.2">small</option><option value="0.33" selected>medium</option><option value="0.6">large</option>
 </select></label>
 <span id="expbox"><label>Exposure <input id="exp" type="number" min="1" max="65523" step="10" style="width:90px"></label>
 <button onclick="get('/set?exposure='+document.getElementById('exp').value)">Set</button>
 <button onclick="step(0.7)">darker</button><button onclick="step(1.4)">brighter</button></span>
 <span id="msg"></span>
</div>
<script>
function get(u){fetch(u).then(r=>r.text()).then(t=>{document.getElementById('msg').textContent=t})}
function step(k){const e=document.getElementById('exp');e.value=Math.max(1,Math.round((+e.value||681)*k));get('/set?exposure='+e.value)}
let first=true;
function poll(){fetch('/stats.json').then(r=>r.json()).then(s=>{
 for(const k of ['L','R']){const v=s[k],el=document.getElementById(k);
  el.textContent=k+' '+(100*v.frac).toFixed(1)+'%  ('+v.score.toFixed(0)+')';
  el.className='eye '+(v.frac>=0.97?'ok':v.frac>=0.85?'near':'far')}
 document.getElementById('fps').textContent=s.fps.toFixed(1)+' fps'+(s.sat_warn?'  - highlights clipped, lower exposure':'');
 if(first){if(s.exposure==null)document.getElementById('expbox').style.display='none';
   else document.getElementById('exp').value=s.exposure;first=false}
}).catch(()=>{}).finally(()=>setTimeout(poll,300))}
poll();
</script></body></html>"""


class DemoSource:
    """A fixed rendered board pair, blurred by an amount that drifts slowly: lets the page and
    the score be tried without cameras (the score should peak when the blur passes zero)."""

    def __init__(self):
        from p6v.board import BoardSpec
        from p6v.capture import SyntheticSource
        src = SyntheticSource(BoardSpec.load(str(ROOT / 'configs' / 'board.json')), frames_per_pose=1)
        pairs = [src.read() for _ in range(4)]            # keep the pose with most detail in the centre
        self.l, self.r, _ = max(pairs, key=lambda p: min(focus_score(p[0]), focus_score(p[1])))
        self.t0 = time.time()

    def read(self):
        time.sleep(1 / 30)
        t = time.time() - self.t0
        out = []
        for img, phase in ((self.l, 0.0), (self.r, 1.3)):
            sigma = 3.0 * abs(np.sin(0.35 * t + phase))
            out.append(cv2.GaussianBlur(img, (0, 0), sigma) if sigma > 0.05 else img)
        return out[0], out[1], time.time()

    def close(self):
        pass


class Viewer:
    def __init__(self, source, device=None, roi=0.33, fps=15, quality=80):
        self.source, self.device = source, device
        self.roi, self.fps, self.quality = roi, fps, quality
        self.track = {'L': PeakTracker(), 'R': PeakTracker()}
        self.lock = threading.Lock()
        self.pair = None
        self.stats = {'L': {}, 'R': {}, 'fps': 0.0, 'sat_warn': False, 'exposure': None}
        self.running = True
        self.error = None

    # ---- capture thread
    def grab_loop(self):
        """Read pairs until stopped.  If the stream drops (e.g. another program opened the camera),
        show the error and keep trying to reopen it: the viewer runs until it is quit."""
        while self.running:
            try:
                self._grab()
            except Exception as e:
                if not self.running:        # we closed the camera ourselves on the way out
                    return
                if self.error is None:
                    print('capture stopped:', repr(e), '- reconnecting', flush=True)
                self.error = repr(e) + ' - reconnecting'
                if not hasattr(self.source, 'reopen'):
                    return
                time.sleep(1.0)
                try:
                    self.source.reopen()
                except Exception as e2:
                    self.error = repr(e2) + ' - retrying'

    def _grab(self):
        n, t_last = 0, time.time()
        while self.running:
            l, r, _ = self.source.read()
            if self.error is not None:          # back after a drop: controls need setting again
                self.error = None
                print('capture resumed', flush=True)
                if self.stats.get('exposure'):
                    threading.Thread(target=self.set_exposure, args=(self.stats['exposure'],), daemon=True).start()
            st = {}
            for eye, img in (('L', l), ('R', r)):
                tr = self.track[eye]
                v = tr.update(focus_score(img, self.roi))
                st[eye] = {'score': v, 'peak': tr.peak, 'frac': tr.fraction(), 'sat': saturation(img)}
            n += 1
            now = time.time()
            with self.lock:
                self.pair = (l, r)
                self.stats.update(st)
                self.stats['sat_warn'] = max(st['L']['sat'], st['R']['sat']) > 0.005
                if now - t_last >= 1.0:
                    self.stats['fps'] = n / (now - t_last)
                    n, t_last = 0, now

    def image(self):
        with self.lock:
            if self.pair is None:
                return None
            l, r = self.pair
            stats = {k: dict(v) for k, v in self.stats.items() if k in ('L', 'R')}
            sat_warn, exposure = self.stats['sat_warn'], self.stats['exposure']
        img = compose(l, r, stats, self.roi)
        status = f"exposure {exposure if exposure is not None else '-'}   ROI {self.roi:.2f}"
        if sat_warn:
            status += '   HIGHLIGHTS CLIPPED: lower the exposure'
        cv2.putText(img, status, (10, img.shape[0] - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1, cv2.LINE_AA)
        if self.error:
            cv2.putText(img, 'NO CAMERA: ' + self.error[:90], (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
        return img

    def jpeg(self):
        img = self.image()
        if img is None:
            return None
        ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        return buf.tobytes() if ok else None

    def set_roi(self, frac):
        self.roi = min(max(float(frac), 0.05), 1.0)
        for tr in self.track.values():
            tr.reset()
        return f'ROI {self.roi:.2f}'

    def window_loop(self, max_seconds=0):
        """Draw the view in an OpenCV window (Jetson monitor). Returns when q/Esc is pressed."""
        name = 'Stereo focus  (r reset  [ ] exposure  1 2 3 ROI  q quit)'
        cv2.namedWindow(name, cv2.WINDOW_NORMAL)
        t0 = time.time()
        while self.running:
            img = self.image()
            if img is not None:
                cv2.imshow(name, img)
            k = cv2.waitKey(max(1, int(1000 / self.fps))) & 0xFF
            if k in (ord('q'), 27) or (max_seconds and time.time() - t0 > max_seconds):
                break
            if k == ord('r'):
                for tr in self.track.values():
                    tr.reset()
            elif k in (ord('['), ord(']')):
                e = self.stats['exposure'] or 681
                print(self.set_exposure(max(1, round(e * (0.7 if k == ord('[') else 1.4)))), flush=True)
            elif k in (ord('1'), ord('2'), ord('3')):
                self.set_roi({ord('1'): 0.2, ord('2'): 0.33, ord('3'): 0.6}[k])
            # Window closed with its X button?  WND_PROP_VISIBLE is always -1 on the Jetson's GTK2
            # build (that quit the viewer at once); AUTOSIZE reads >= 0 while the window exists.
            if cv2.getWindowProperty(name, cv2.WND_PROP_AUTOSIZE) < 0:
                break
        cv2.destroyAllWindows()

    # ---- controls
    def v4l2(self, *args):
        if not self.device:
            return 'no V4L2 device (demo or non-V4L2 source)'
        r = subprocess.run(['v4l2-ctl', '-d', self.device, *args], capture_output=True, text=True, timeout=5)
        return (r.stdout + r.stderr).strip()

    def set_exposure(self, value):
        # The Arducam driver applies controls only while streaming: we are streaming.
        out = self.v4l2('-c', f'exposure={int(value)}')
        self.stats['exposure'] = self.read_exposure()
        for tr in self.track.values():
            tr.reset()
        return out or f"exposure {self.stats['exposure']}"

    def read_exposure(self):
        if not self.device:
            return None
        m = re.search(r'exposure:\s*(\d+)', self.v4l2('-C', 'exposure'))
        return int(m.group(1)) if m else None


def make_handler(viewer):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def send_text(self, text, ctype='text/plain; charset=utf-8', code=200):
            body = text.encode()
            self.send_response(code)
            self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            u = urlparse(self.path)
            q = parse_qs(u.query)
            if u.path == '/':
                return self.send_text(PAGE, 'text/html; charset=utf-8')
            if u.path == '/stats.json':
                with viewer.lock:
                    s = json.loads(json.dumps(viewer.stats, default=float))
                s['error'] = viewer.error
                return self.send_text(json.dumps(s), 'application/json')
            if u.path == '/reset':
                for tr in viewer.track.values():
                    tr.reset()
                return self.send_text('peaks reset')
            if u.path == '/set':
                msg = []
                if 'roi' in q:
                    msg.append(viewer.set_roi(q['roi'][0]))
                if 'exposure' in q:
                    msg.append(viewer.set_exposure(q['exposure'][0]))
                return self.send_text('; '.join(msg) or 'nothing set')
            if u.path == '/stream.mjpg':
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                try:
                    while viewer.running:
                        t = time.time()
                        jpg = viewer.jpeg()
                        if jpg:
                            self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: '
                                             + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
                        time.sleep(max(0.0, 1 / viewer.fps - (time.time() - t)))
                except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                    pass
                return None
            return self.send_text('not found', code=404)
    return Handler


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--camera', default=DEFAULT_CAMERA, help='GStreamer pipeline, /dev/video path or index (side-by-side frame)')
    ap.add_argument('--camera-right', help='second device when --layout two')
    ap.add_argument('--layout', choices=['side_by_side', 'two'], default='side_by_side')
    ap.add_argument('--swap', action='store_true', help='left/right are swapped in the frame')
    ap.add_argument('--rotate', type=int, choices=[0, 180], default=180,
                    help="turn each eye's image (default 180: the boards sit upside down in the stereo head)")
    ap.add_argument('--demo', action='store_true', help='rendered board with drifting blur, no cameras')
    ap.add_argument('--device', help='V4L2 device for exposure control (default: taken from --camera)')
    ap.add_argument('--exposure', type=int, help='exposure to set once streaming (1-65523; driver default 681)')
    ap.add_argument('--host', default='0.0.0.0')
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--fps', type=float, default=15, help='stream rate to the browser')
    ap.add_argument('--roi', type=float, default=0.33, help='centre region scored, as a fraction of width/height')
    ap.add_argument('--window', action='store_true', help="also show the view in a window (the Jetson's monitor)")
    ap.add_argument('--max-seconds', type=float, default=0, help='quit after this long (0 = run until stopped; for tests)')
    a = ap.parse_args()

    if a.demo:
        source, device = DemoSource(), None
    else:
        from p6v.capture import CameraSource
        source = CameraSource(a.camera, a.camera_right, a.layout, a.swap, a.rotate)
        m = re.search(r'/dev/video\d+', a.camera)
        device = a.device or (m.group(0) if m else None)
    viewer = Viewer(source, device, roi=a.roi, fps=a.fps)
    threading.Thread(target=viewer.grab_loop, daemon=True).start()
    # Touch V4L2 controls only once frames flow: the driver applies them only while streaming.
    t0 = time.time()
    while viewer.pair is None and viewer.error is None and time.time() - t0 < 15:
        time.sleep(0.1)
    if viewer.pair is None:
        print('No frames from the camera after 15 s:', viewer.error or 'timeout', flush=True)
    if a.exposure:
        print(viewer.set_exposure(a.exposure))
    viewer.stats['exposure'] = viewer.read_exposure()

    server = ThreadingHTTPServer((a.host, a.port), make_handler(viewer))
    server.daemon_threads = True
    print(f'Focus view on http://{a.host}:{a.port}  (from the PC: http://<jetson-ip>:{a.port})  Ctrl+C stops', flush=True)
    if a.max_seconds:
        threading.Timer(a.max_seconds, server.shutdown).start()
    try:
        if a.window:
            threading.Thread(target=server.serve_forever, daemon=True).start()
            viewer.window_loop(a.max_seconds)
        else:
            server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        viewer.running = False
        server.server_close()
        source.close()


if __name__ == '__main__':
    main()
