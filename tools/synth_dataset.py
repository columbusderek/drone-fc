"""Make a synthetic stereo calibration dataset with known truth (Step 1 harness).

  python tools/synth_dataset.py data/synth_calib --views 30 --seed 1 [--baseline-mm 120]
  python tools/stereo_calibrate.py data/synth_calib      # then compare: it prints a truth check
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from p6v import synth  # noqa: E402
from p6v.board import BoardSpec  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('out')
    ap.add_argument('--views', type=int, default=30)
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--baseline-mm', type=float, default=120)
    ap.add_argument('--noise', type=float, default=2.0, help='pixel noise sigma, grey levels')
    ap.add_argument('--board', default=str(ROOT / 'configs' / 'board.json'))
    a = ap.parse_args()
    spec = BoardSpec.load(a.board)
    rig = synth.nominal_rig(a.baseline_mm / 1000, seed=a.seed)
    t = synth.make_dataset(a.out, spec, rig, a.views, a.seed, noise=a.noise)
    print(f"Wrote {len(t['views'])} pairs and truth.json to {a.out}")


if __name__ == '__main__':
    main()
