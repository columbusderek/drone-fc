"""Capture station for the registration route (plan Step 4); runs on the Jetson.

    ~/parol6/drone-fc/run_capture_station.sh            # on the Jetson (desktop terminal or ssh)

Owns the camera while it runs: close the focus viewer / track_cube first, and do not start those until
this is stopped (Ctrl+C).  Listens on TCP port 50660 for the PC (parol6-generic/host/arm.py `register` command, or
parol6-generic/host/capture_client.py ping|capture), and saves each capture to
~/parol6/data/register_<date>_<time>/[<route log name>/] (capture_NN.json + left_NN.png / right_NN.png).
--source DIR replays a folder of left_*.png / right_*.png pairs instead of the camera (tests).
"""
import argparse
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from p6v.capture import CameraSource, FolderSource  # noqa: E402
from p6v.cube import CubeSpec  # noqa: E402
from p6v.station import PORT, Station  # noqa: E402
from p6v.core import make_tracker  # noqa: E402
from p6v.track import StereoRig  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


class LoopFolder(FolderSource):
    """Folder replay that loops forever (a still scene for tests)."""

    def read(self):
        if self.i >= len(self.lefts):
            self.i = 0
        time.sleep(.02)
        return super().read()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--camera', default='/dev/video0')
    ap.add_argument('--source', help='folder of left_*/right_*.png pairs instead of the camera')
    ap.add_argument('--rotate', type=int, choices=[0, 180], default=180)
    ap.add_argument('--calib', default=str(ROOT / 'configs' / 'stereo_calibration.json'))
    ap.add_argument('--cube', default=str(ROOT / 'configs' / 'marker_cube.json'))
    ap.add_argument('--engine', choices=['auto', 'cpp', 'python'], default='auto', help='auto: C++ if built')
    ap.add_argument('--port', type=int, default=PORT)
    ap.add_argument('--out', help="default ~/parol6/data/register_<date>_<time>")
    a = ap.parse_args()
    spec = CubeSpec.load(a.cube)
    cal = json.loads(Path(a.calib).read_text())
    tracker = make_tracker(spec, StereoRig.from_calibration(cal), a.engine, printer=lambda m: print(m, flush=True))
    out = Path(a.out) if a.out else Path.home() / 'parol6' / 'data' / f"register_{time.strftime('%Y-%m-%d_%H%M%S')}"
    src = LoopFolder(a.source) if a.source else CameraSource(a.camera, layout='side_by_side', rotate=a.rotate)
    station = Station(src, tracker, out, printer=lambda m: print(m, flush=True))
    (out / 'station.json').write_text(json.dumps(dict(calibration=a.calib, calibration_created=cal.get('created'),
                                                      cube=a.cube, marker_m=spec.marker_m, camera=a.source or a.camera,
                                                      rotate=a.rotate, started=time.strftime('%Y-%m-%d %H:%M:%S')),
                                                 indent=1))
    try:
        print(f'calibration {a.calib} ({cal.get("created", "?")}), cube marker {spec.marker_m * 1000:.1f} mm', flush=True)
        station.serve(port=a.port)
    except KeyboardInterrupt:
        pass
    finally:
        station.close()
        print('capture station stopped', flush=True)


if __name__ == '__main__':
    main()
