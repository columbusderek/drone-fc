"""Live pose of the marker cube from the calibrated stereo head (plan Step 4, Mode A).

On the Jetson's monitor (terminal on its desktop):
  ~/parol6/parol6-generic/run_track_cube.sh                 # window + console
  keys: s start/stop a static run (repeatability)   c clear   q or Esc quit
Over ssh, no window:
  python3 tools/track_cube.py --headless --static 300        # 300 frames, then the repeatability report

Prints the cube pose in the left-camera frame (mm, deg), the reprojection RMS and which markers each
eye used.  A static run collects poses with the cube held still (arm stopped, power on) and reports
the 1-sigma scatter: the plan's exit target is under 0.1 mm.  Every pose goes to a JSON-lines log
in ~/parol6/data/track_<date>_<time>.jsonl (--log to choose).

Keep the calibration board out of view: its DICT_4X4_250 markers 0-4 look the same as the cube's.
"""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from p6v import geom  # noqa: E402
from p6v.capture import CameraSource  # noqa: E402
from p6v.cube import CubeSpec  # noqa: E402
from p6v.core import make_tracker  # noqa: E402
from p6v.track import StereoRig, repeatability  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


def draw(left, right, dets, pose, tracker, static_info, scale=0.5):
    out = []
    for eye, img, d, Tc, K, dist in (('L', left, dets[0], np.eye(4), tracker.rig.K_l, tracker.rig.d_l),
                                     ('R', right, dets[1], tracker.rig.T_rl, tracker.rig.K_r, tracker.rig.d_r)):
        v = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
        for i, c in d.items():
            cv2.polylines(v, [np.round(c).astype(np.int32)], True, (0, 200, 0), 1, cv2.LINE_AA)
            cv2.putText(v, str(i), tuple(np.round(c.mean(0)).astype(int)), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 0), 2)
        if pose.ok:
            T = Tc @ pose.T_left_target
            axes = geom.project(K, dist, T, np.array([[0, 0, 0], [0.04, 0, 0], [0, 0.04, 0], [0, 0, 0.04]]))
            o = tuple(np.round(axes[0]).astype(int))
            for k, col in enumerate(((0, 0, 255), (0, 255, 0), (255, 0, 0))):
                cv2.line(v, o, tuple(np.round(axes[k + 1]).astype(int)), col, 2, cv2.LINE_AA)
        v = cv2.resize(v, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        cv2.putText(v, 'LEFT' if eye == 'L' else 'RIGHT', (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 200, 255), 2)
        out.append(v)
    img = np.hstack(out)
    panel = np.zeros((60, img.shape[1], 3), np.uint8)
    cv2.putText(panel, pose.summary(), (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                (255, 255, 255) if pose.ok else (0, 0, 255), 1, cv2.LINE_AA)
    cv2.putText(panel, static_info, (8, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 200, 255), 1, cv2.LINE_AA)
    return np.vstack([img, panel])


def fmt_rep(r):
    if not r:
        return 'static: need 2+ poses'
    sx, sy, sz = r['sd_mm']
    return (f"static n={r['n']}  1-sigma x {sx:.3f} y {sy:.3f} z {sz:.3f} mm  3D {r['sd_3d_mm']:.3f} mm  "
            f"rot {r['sd_rot_deg']:.4f} deg  {'PASS' if r['sd_3d_mm'] < 0.1 else 'over 0.1 mm'}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--camera', default='/dev/video0')
    ap.add_argument('--rotate', type=int, choices=[0, 180], default=180)
    ap.add_argument('--swap', action='store_true')
    ap.add_argument('--calib', default=str(ROOT / 'configs' / 'stereo_calibration.json'))
    ap.add_argument('--cube', default=str(ROOT / 'configs' / 'marker_cube.json'))
    ap.add_argument('--headless', action='store_true', help='no window (ssh)')
    ap.add_argument('--allow-mono', action='store_true', help='accept poses from one eye only (depth ~50x worse)')
    ap.add_argument('--engine', choices=['auto', 'cpp', 'python'], default='auto', help='auto: C++ if built')
    ap.add_argument('--static', type=int, default=0, help='collect this many poses, report repeatability, quit')
    ap.add_argument('--max-seconds', type=float, default=0)
    ap.add_argument('--log', help='JSON-lines pose log (default ~/parol6/data/track_<date>_<time>.jsonl)')
    a = ap.parse_args()

    spec = CubeSpec.load(a.cube)
    if not spec.verified:
        print(f'WARNING: {a.cube} not verified: measure a printed marker and enter marker_m (scales every distance).')
    cal = json.loads(Path(a.calib).read_text())
    tracker = make_tracker(spec, StereoRig.from_calibration(cal), a.engine, allow_mono=a.allow_mono)
    log_path = Path(a.log) if a.log else Path.home() / 'parol6' / 'data' / f"track_{time.strftime('%Y-%m-%d_%H%M%S')}.jsonl"
    log_path.parent.mkdir(parents=True, exist_ok=True)
    log = log_path.open('w')
    print(f'calibration {a.calib} ({cal.get("created", "?")}), cube marker {spec.marker_m * 1000:.2f} mm, log {log_path}', flush=True)

    src = CameraSource(a.camera, layout='side_by_side', swap=a.swap, rotate=a.rotate)
    static = [] if a.static else None
    t0 = last_print = time.time()
    n, t_rate, fps = 0, time.time(), 0.0
    work, delay, stamps = [], [], []            # ms: frame in hand -> pose, driver's time stamp -> pose; s
    name = 'Marker cube  (s static run  c clear  q quit)'
    try:
        while True:
            if a.max_seconds and time.time() - t0 > a.max_seconds:
                break
            left, right, t = src.read()
            t_work = time.monotonic()
            dets = tracker.detect_next(left, right)
            pose = tracker.estimate(left, right, dets=dets)
            done = time.monotonic()
            work.append(1000 * (done - t_work))
            stamps.append(done)
            age = tracker.hw_clock() - src.t_driver if hasattr(tracker, 'hw_clock') else 0
            if 0 < age < 2:
                delay.append(1000 * age)
            n += 1
            if time.time() - t_rate >= 1:
                fps, n, t_rate = n / (time.time() - t_rate), 0, time.time()
            rec = {'t': t, 'ok': pose.ok, 'ids_l': pose.ids_l, 'ids_r': pose.ids_r, 'method': pose.method,
                   'rms_px': pose.rms_px, 'reason': pose.reason}
            if pose.ok:
                rec['T_left_target'] = pose.T_left_target.tolist()
            log.write(json.dumps(rec) + '\n')
            if static is not None and pose.ok:
                static.append(pose)
            info = (fmt_rep(repeatability(static)) if static is not None else 'press s to start a static run') + f'   {fps:.0f} fps'
            if time.time() - last_print > 0.5:
                print(pose.summary(), '|', info, flush=True)
                last_print = time.time()
            if a.static and static is not None and len(static) >= a.static:
                break
            if not a.headless:
                cv2.imshow(name, draw(left, right, dets, pose, tracker, info))
                k = cv2.waitKey(1) & 0xFF
                if k in (ord('q'), 27) or cv2.getWindowProperty(name, cv2.WND_PROP_AUTOSIZE) < 0:
                    break
                if k == ord('s'):
                    if static is None:
                        static = []
                    else:
                        r = repeatability(static)
                        print('STATIC RUN:', fmt_rep(r), flush=True)
                        log.write(json.dumps({'static_result': r}) + '\n')
                        static = None
                elif k == ord('c') and static is not None:
                    static = []
    except KeyboardInterrupt:
        pass
    finally:
        src.close()
        if not a.headless:
            cv2.destroyAllWindows()
    if static:
        r = repeatability(static)
        print('STATIC RUN:', fmt_rep(r), flush=True)
        log.write(json.dumps({'static_result': r}) + '\n')
    if len(stamps) > 10:
        pc = lambda v: f'median {np.median(v):.1f}, p95 {np.percentile(v, 95):.1f}, worst {max(v):.1f} ms'
        # The first frames include the start of the stream.
        print(f'{len(stamps)} frames, {(len(stamps) - 6) / (stamps[-1] - stamps[5]):.1f}/s; finding + pose {pc(work[5:])}')
        if len(delay) > 10:
            print(f'camera time stamp -> pose: {pc(delay[5:])}')
    log.close()


if __name__ == '__main__':
    main()
