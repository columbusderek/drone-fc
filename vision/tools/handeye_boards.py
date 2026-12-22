"""Board poses at the hand-eye route's marks (plan Step 8), on the Jetson after `register handeye_route`.

    python3 tools/handeye_boards.py ~/parol6/data/vo_<date>_<time> [--run register_...]

For every mark in marks.jsonl: the ChArUco board (configs/depth_target_letter.json) in the full-size left/right
pair saved with the mark, its pose in the left camera from the triangulated corners (p6v.depth.board_plane, the
stereo calibration's spacing; misfit in mm) and the left eye alone (PnP, printed size) for comparison. Writes
handeye_boards.json next to marks.jsonl, with each mark's meta (the arm's pulses and phi at the stop).
parol6-generic/host/hand_eye.py solves the camera on the holder from it.
"""
import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from p6v import geom  # noqa: E402
from p6v.board import BoardSpec, Detector  # noqa: E402
from p6v.depth import board_plane  # noqa: E402
from p6v.station import run_dir  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


def board_poses(folder, run=None, board=ROOT / 'configs' / 'depth_target_letter.json',
                calib=ROOT / 'configs' / 'stereo_calibration.json', min_corners=8):
    folder = Path(folder)
    spec, cal = BoardSpec.load(board), json.loads(Path(calib).read_text())
    det = Detector(spec)
    Kl, dl = np.array(cal['left']['K'], float), np.array(cal['left']['dist'], float)
    with open(folder / 'marks.jsonl') as f:
        marks = [json.loads(l) for l in f if l.strip()]
    if run:
        marks = [m for m in marks if m.get('meta', {}).get('run') == run]
    latest = {}
    for m in marks:                       # a retried capture: the last mark of each index counts
        latest[m['index']] = m
    out = []
    for idx in sorted(latest):
        m = latest[idx]
        sub = run_dir(folder, m.get('meta'))
        pics = [sub / f'mark_{idx:02d}_{e}.png' for e in ('left', 'right')]
        rec = dict(index=idx, meta=m.get('meta') or {}, frame=m.get('frame'), still=m.get('still'))
        if not all(p.exists() for p in pics):
            rec['reason'] = 'mark pictures missing'
            out.append(rec)
            continue
        dl_, dr_ = [det.detect(cv2.imread(str(p), cv2.IMREAD_GRAYSCALE)) for p in pics]
        rec['corners'] = [int(len(dl_[0])), int(len(dr_[0]))]
        fit = board_plane(cal, spec, dl_, dr_, min_corners=min_corners)
        if fit is None:
            rec['reason'] = f'board not seen by both eyes ({rec["corners"][0]}/{rec["corners"][1]} corners)'
            out.append(rec)
            continue
        T, rms, dz = fit
        ok, rv, tv = cv2.solvePnP(spec.corners_m()[dl_[0]], dl_[1], Kl, dl)
        rec.update(T_left_board=np.round(T, 6).tolist(), fit_rms_mm=round(rms * 1000, 3),
                   one_eye_dz_mm=round(dz * 1000, 2), T_left_board_one_eye=np.round(geom.from_rvec(rv, tv), 6).tolist(),
                   distance_m=round(float(np.linalg.norm(T[:3, 3])), 4))
        out.append(rec)
    return dict(folder=str(folder), run=run, board=str(board), calibration=str(calib),
                calibration_created=cal.get('created'), board_spec=json.loads(Path(board).read_text()), marks=out)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder', help='the recorder folder (~/parol6/data/vo_...)')
    ap.add_argument('--run', help='only marks of this register run (default: all)')
    ap.add_argument('--board', default=str(ROOT / 'configs' / 'depth_target_letter.json'))
    ap.add_argument('--calib', default=str(ROOT / 'configs' / 'stereo_calibration.json'))
    a = ap.parse_args()
    res = board_poses(a.folder, a.run, a.board, a.calib)
    path = Path(a.folder) / 'handeye_boards.json'
    path.write_text(json.dumps(res, indent=1))
    for r in res['marks']:
        if 'T_left_board' in r:
            print(f"mark {r['index']:2d}: {r['corners'][0]}/{r['corners'][1]} corners, {r['distance_m']:.3f} m, "
                  f"fit {r['fit_rms_mm']:.2f} mm, one eye {r['one_eye_dz_mm']:+.1f} mm")
        else:
            print(f"mark {r['index']:2d}: {r['reason']}")
    print(f"wrote {path} ({sum('T_left_board' in r for r in res['marks'])} of {len(res['marks'])} with the board)")


if __name__ == '__main__':
    main()
