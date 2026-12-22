"""Calibrate a stereo pair from a folder of left_XXXX.png / right_XXXX.png images.

  python tools/stereo_calibrate.py data/calib_2026-12-05 [--board configs/board.json] [--out file.json]

Writes the calibration JSON (schema p6v.stereo_calibration/1) and prints the REQ-A4 report:
reprojection <= 0.3 px RMS, rectified epipolar <= 0.5 px (p95), known distance within 0.2 %.
If the folder holds truth.json (synthetic data), the result is also compared with the truth.
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from p6v import calib, geom  # noqa: E402
from p6v.board import BoardSpec  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


def pairs(folder):
    for lp in sorted(Path(folder).glob('left_*.png')):
        rp = lp.with_name(lp.name.replace('left_', 'right_'))
        if rp.exists():
            yield lp.stem.split('_', 1)[1], cv2.imread(str(lp), 0), cv2.imread(str(rp), 0)


def compare_truth(result, truth):
    t = truth['rig']
    out = {}
    for eye in ('left', 'right'):
        K, Kt = np.array(result[eye]['K']), np.array(t[eye]['K'])
        out[eye] = dict(fx_pct=float((K[0, 0] - Kt[0, 0]) / Kt[0, 0] * 100), fy_pct=float((K[1, 1] - Kt[1, 1]) / Kt[1, 1] * 100),
                        cx_px=float(K[0, 2] - Kt[0, 2]), cy_px=float(K[1, 2] - Kt[1, 2]))
    T, Tt = np.array(result['T_right_left']), np.array(t['T_right_left'])
    out['baseline_pct'] = float((np.linalg.norm(T[:3, 3]) - np.linalg.norm(Tt[:3, 3])) / np.linalg.norm(Tt[:3, 3]) * 100)
    out['rotation_deg'] = float(np.degrees(geom.rotation_angle(T[:3, :3] @ Tt[:3, :3].T)))
    return out


def run(folder, board, out=None, log=print):
    spec = BoardSpec.load(board)
    log(f'Board {spec.squares_x}x{spec.squares_y}, square {spec.square_m * 1000:.3f} mm, {spec.dictionary}'
        + ('' if spec.verified else '  (NOT VERIFIED: measure the square size)'))
    log('Detecting corners')
    L, R, size = calib.detect_pairs(pairs(folder), spec, log=log)
    result = calib.calibrate_stereo(L, R, spec, size, log=log)
    tp = Path(folder) / 'truth.json'
    if tp.exists():
        result['truth_check'] = compare_truth(result, json.loads(tp.read_text()))
    out = Path(out or Path(folder) / 'stereo_calibration.json')
    calib.save(result, out)
    log('')
    for line in calib.summary_lines(result):
        log(line)
    if 'truth_check' in result:
        tc = result['truth_check']
        log(f"Truth check: fx {tc['left']['fx_pct']:+.3f} % / {tc['right']['fx_pct']:+.3f} %, "
            f"cx {tc['left']['cx_px']:+.2f} / {tc['right']['cx_px']:+.2f} px, baseline {tc['baseline_pct']:+.3f} %, "
            f"rotation {tc['rotation_deg']:.4f} deg")
    log(f'Wrote {out}')
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder')
    ap.add_argument('--board', default=str(ROOT / 'configs' / 'board.json'))
    ap.add_argument('--out')
    a = ap.parse_args()
    r = run(a.folder, a.board, a.out)
    sys.exit(0 if all(v for k, v in r['report']['pass'].items()) else 1)


if __name__ == '__main__':
    main()
