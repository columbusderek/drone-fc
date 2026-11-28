"""Render a board JSON to a print-ready PNG at true scale (for a paper-on-glass backup board).

  python tools/make_board.py configs/board_print_a4.json board.png --dpi 600

Print at 100 % (no "fit to page"), then MEASURE the printed square size and put it in the JSON
with "verified": true. Printers scale by a fraction of a percent, which matters at 0.2 %.
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2  # noqa: E402

from p6v.board import BoardSpec, render  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('board')
    ap.add_argument('png')
    ap.add_argument('--dpi', type=int, default=600)
    a = ap.parse_args()
    spec = BoardSpec.load(a.board)
    img, _, ppm = render(spec, a.dpi / 0.0254, margin_m=0.01)
    cv2.imwrite(a.png, img)
    w, h = spec.size_m()
    print(f'{a.png}: {img.shape[1]}x{img.shape[0]} px at {a.dpi} dpi = '
          f'{img.shape[1] / a.dpi * 25.4:.1f} x {img.shape[0] / a.dpi * 25.4:.1f} mm '
          f'(board {w * 1000:.1f} x {h * 1000:.1f} mm + 10 mm margin). Print at 100 %.')


if __name__ == '__main__':
    main()
