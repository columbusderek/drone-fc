"""Visual odometry recorder (plan Step 8), on the Jetson, head on the wrist.

    ~/parol6/parol6-generic/run_vo_record.sh            # on the Jetson (desktop terminal or ssh)

Owns the camera while it runs (close the depth/focus viewers first; Ctrl+C stops it). Answers the PC's `register`
/ `capture` on TCP port 50660 with a mark of the still stop, and writes frame pairs only while a route runs (the
arm session sends record on/off), into ~/parol6/data/vo_<date>_<time>/<run>/ (p6v/vo_record.py). --always writes
from the start into the folder itself (hand-held or standalone use). --source DIR replays left_*/right_*.png pairs instead (tests).
"""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from p6v.capture import CameraSource, FolderSource  # noqa: E402
from p6v.vo_record import PORT, Recorder  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


class LoopFolder(FolderSource):
    """Folder replay that loops forever at ~50 pairs/s (tests)."""

    def read(self):
        if self.i >= len(self.lefts):
            self.i = 0
        time.sleep(.02)
        return super().read()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--camera', default='/dev/video0')
    ap.add_argument('--source', help='folder of left_*/right_*.png pairs instead of the camera')
    ap.add_argument('--rotate', type=int, choices=[0, 180], default=180, help='as the calibration and depth viewer')
    ap.add_argument('--scale', type=float, default=0.5, help='recorded size (0.5 = 640x400 per eye, as depth)')
    ap.add_argument('--calib', default=str(ROOT / 'configs' / 'stereo_calibration.json'))
    ap.add_argument('--port', type=int, default=PORT)
    ap.add_argument('--always', action='store_true', help='write every frame from the start (no PC route needed)')
    ap.add_argument('--out', help='default ~/parol6/data/vo_<date>_<time>')
    a = ap.parse_args()
    out = Path(a.out) if a.out else Path.home() / 'parol6' / 'data' / f"vo_{time.strftime('%Y-%m-%d_%H%M%S')}"
    src = LoopFolder(a.source) if a.source else CameraSource(a.camera, layout='side_by_side', rotate=a.rotate)
    cal = json.loads(Path(a.calib).read_text()) if Path(a.calib).exists() else {}
    rec = Recorder(src, out, a.scale, printer=lambda m: print(m, flush=True),
                   settings=dict(camera=a.source or a.camera, rotate=a.rotate, calibration=a.calib,
                                 calibration_created=cal.get('created')), always=a.always)
    import signal

    def _term(*_):                      # kill / timeout / ssh hang-up: stop as Ctrl+C does (files closed cleanly)
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _term)
    if hasattr(signal, 'SIGHUP'):
        signal.signal(signal.SIGHUP, _term)
    print(f"{'recording' if a.always else 'waiting for routes (record on/off from the PC)'}; marks and recordings in "
          f"{out} at {a.scale:g} size; Ctrl+C to stop", flush=True)
    last = time.time()
    try:
        import threading
        stop = threading.Event()
        t = threading.Thread(target=rec.serve, kwargs=dict(port=a.port, stop=stop), daemon=True)
        t.start()
        while t.is_alive():
            time.sleep(1)
            if time.time() - last >= 10:
                last = time.time()
                print(rec.summary(), flush=True)
    except KeyboardInterrupt:
        stop.set()
    finally:
        rec.close()
        print(f'stopped: {rec.summary()}', flush=True)


if __name__ == '__main__':
    main()
