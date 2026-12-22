"""Print sheet of the five marker-cube labels (matte label paper, BOM row "Matte label paper").

  python tools/make_cube_markers.py cube_markers.png [--dpi 600] [--config configs/marker_cube.json]

Print at 100 % (no "fit to page"), measure one marker's black square with calipers, and put the
measured size in configs/marker_cube.json as marker_m with "verified": true.
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2  # noqa: E402

from p6v.cube import CubeSpec, marker_sheet  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('png')
    ap.add_argument('--dpi', type=int, default=600)
    ap.add_argument('--config', default=str(ROOT / 'configs' / 'marker_cube.json'))
    a = ap.parse_args()
    spec = CubeSpec.load(a.config) if Path(a.config).exists() else CubeSpec()
    img = marker_sheet(spec, a.dpi)
    cv2.imwrite(a.png, img)
    print(f'{a.png}: {img.shape[1]}x{img.shape[0]} px at {a.dpi} dpi '
          f'({img.shape[1] / a.dpi * 25.4:.0f} x {img.shape[0] / a.dpi * 25.4:.0f} mm). Print at 100 %.')


if __name__ == '__main__':
    main()
