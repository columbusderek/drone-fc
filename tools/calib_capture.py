"""Capture stereo calibration pairs with live guidance, then (optionally) calibrate.

Examples
  python tools/calib_capture.py --synthetic --out data/calib_dryrun --auto --headless --target 30
  python tools/calib_capture.py --camera /dev/video0 --layout side_by_side --out data/calib_2026-12-05
  python tools/calib_capture.py --camera "v4l2src device=/dev/video0 ! video/x-raw,format=GRAY8 ! appsink" ...

Hold the board still in each new position; vary distance (0.3-1.2 m), tilt (up to ~45 deg)
and image position until both coverage figures pass 70 %. Corners must be seen by both eyes.
"""
import argparse
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2  # noqa: E402

from p6v import calib  # noqa: E402
from p6v.board import BoardSpec  # noqa: E402
from p6v.capture import CameraSource, FolderSource, Session, SyntheticSource, overlay  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=True)
    src.add_argument('--synthetic', action='store_true', help='rendered board, no hardware')
    src.add_argument('--camera', help='device path, index or GStreamer pipeline (left, or the combined frame)')
    src.add_argument('--folder', help='replay a folder of left_/right_ pairs')
    ap.add_argument('--camera-right', help="second device when --layout two")
    ap.add_argument('--layout', choices=['side_by_side', 'two'], default='side_by_side')
    ap.add_argument('--swap', action='store_true', help='left/right are swapped in the frame')
    ap.add_argument('--rotate', type=int, choices=[0, 180], default=180,
                    help="turn each eye's image (default 180: the boards sit upside down in the stereo head)")
    ap.add_argument('--board', default=str(ROOT / 'configs' / 'board.json'))
    ap.add_argument('--out', required=True)
    ap.add_argument('--target', type=int, default=30)
    ap.add_argument('--auto', action='store_true', help='start with auto-capture on')
    ap.add_argument('--headless', action='store_true', help='no window (e.g. over ssh): auto-capture only')
    ap.add_argument('--no-calibrate', action='store_true')
    ap.add_argument('--max-seconds', type=float, default=0, help='stop after this long (0 = no limit)')
    a = ap.parse_args()

    spec = BoardSpec.load(a.board)
    if not spec.verified:
        print(f'WARNING: {a.board} is not marked verified: measure the square size on the real board first.')
    if a.synthetic:
        source = SyntheticSource(spec)
    elif a.folder:
        source = FolderSource(a.folder)
    else:
        source = CameraSource(a.camera, a.camera_right, a.layout, a.swap, a.rotate)
    session = Session(a.out, spec, target=a.target)
    auto = a.auto or a.headless
    start = time.time()
    last_print = 0
    try:
        while len(session.saved) < a.target:
            if a.max_seconds and time.time() - start > a.max_seconds:
                break
            try:
                left, right, t = source.read()
            except StopIteration:
                break
            key = -1
            res = session.process(left, right, t, force=False, auto=auto)
            if not a.headless:
                cv2.imshow('p6v calibration capture', overlay(left, right, res, session))
                key = cv2.waitKey(1) & 0xFF
                if key == ord(' '):
                    res = session.process(left, right, t, force=True, auto=False)
                elif key == ord('a'):
                    auto = not auto
                elif key == ord('q'):
                    break
            if res['saved'] or time.time() - last_print > 2:
                cl, cr = session.coverage(res['size']) if session.dets_l else (0, 0)
                print(f"saved {len(session.saved):3d}/{a.target}  coverage L {cl:.0%} R {cr:.0%}  "
                      f"common {res['stats'].n_common:3d}  {res['status']}{'  SAVED' if res['saved'] else ''}",
                      flush=True)
                last_print = time.time()
    finally:
        source.close()
        if not a.headless:
            cv2.destroyAllWindows()
    print(f'{len(session.saved)} pairs in {a.out}')
    if not a.no_calibrate and len(session.saved) >= 8:
        from stereo_calibrate import run
        run(a.out, a.board, Path(a.out) / 'stereo_calibration.json')


if __name__ == '__main__':
    main()
