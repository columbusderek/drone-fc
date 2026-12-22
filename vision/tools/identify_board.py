"""Identify a ChArUco board from a photo: which ArUco dictionary, and the grid size.

  python tools/identify_board.py photo.png [--write configs/board.json --square-mm 25.4]

Tries the common dictionaries, picks the one with the most valid markers, infers the square
count from the highest marker id, and checks the guess by detecting ChArUco corners with it.
The square size cannot come from a photo: read it off the board (AndyMark prints its specs on
the board) or measure across several squares with calipers, then pass --square-mm.
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2  # noqa: E402
import numpy as np  # noqa: E402

from p6v.board import BoardSpec, Detector  # noqa: E402

DICTS = ['DICT_4X4_50', 'DICT_4X4_100', 'DICT_4X4_250', 'DICT_4X4_1000', 'DICT_5X5_50', 'DICT_5X5_100',
         'DICT_5X5_250', 'DICT_5X5_1000', 'DICT_6X6_50', 'DICT_6X6_100', 'DICT_6X6_250', 'DICT_6X6_1000',
         'DICT_7X7_50', 'DICT_7X7_100', 'DICT_7X7_250', 'DICT_7X7_1000', 'DICT_ARUCO_ORIGINAL', 'DICT_APRILTAG_36h11']


def candidate_grids(n_markers):
    """(squares_x, squares_y) with floor(x*y/2) == n_markers, landscape, plausible sizes."""
    out = []
    for x in range(3, 30):
        for y in range(3, x + 1):
            if (x * y) // 2 == n_markers:
                out.append((x, y))
    return out


def identify(gray, log=print):
    best = None
    for name in DICTS:
        d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))
        _, ids, _ = cv2.aruco.ArucoDetector(d).detectMarkers(gray)
        n = 0 if ids is None else len(ids)
        if n and (best is None or n > best[1]):
            best = (name, n, ids.ravel())
    if best is None:
        raise SystemExit('No ArUco markers found in any common dictionary')
    name, n, ids = best
    log(f'Dictionary {name}: {n} markers, ids {ids.min()}..{ids.max()}')
    results = []
    for n_markers in range(ids.max() + 1, ids.max() + 4):
        for sx, sy in candidate_grids(n_markers):
            for legacy in (False, True):
                for (x, y) in ((sx, sy), (sy, sx)):
                    spec = BoardSpec(x, y, 0.02, 0.015, name, legacy)
                    try:
                        cids, _ = Detector(spec).detect(gray)
                    except cv2.error:
                        continue
                    results.append((len(cids), x, y, legacy))
    if not results:
        raise SystemExit('Could not match a grid; photograph the whole board square-on')
    results.sort(reverse=True)
    for r in results[:5]:
        log(f'  {r[1]}x{r[2]} squares, legacy={r[3]}: {r[0]} ChArUco corners')
    n, x, y, legacy = results[0]
    return name, x, y, legacy


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('photo')
    ap.add_argument('--write', help='write a board JSON with the result')
    ap.add_argument('--square-mm', type=float, help='measured chessboard square side')
    ap.add_argument('--marker-mm', type=float, help='measured marker side (default 0.75 x square)')
    a = ap.parse_args()
    gray = cv2.imread(a.photo, cv2.IMREAD_GRAYSCALE)
    if gray is None:
        raise SystemExit(f'Cannot read {a.photo}')
    name, x, y, legacy = identify(gray)
    print(f'Best match: {x}x{y} squares, {name}, legacy pattern {legacy}')
    if a.write:
        if not a.square_mm:
            raise SystemExit('--write needs --square-mm (measured on the board)')
        marker = a.marker_mm or a.square_mm * 0.75
        BoardSpec(x, y, a.square_mm / 1000, marker / 1000, name, legacy, name=Path(a.photo).stem,
                  verified=True).save(a.write)
        print(f'Wrote {a.write}')


if __name__ == '__main__':
    main()
