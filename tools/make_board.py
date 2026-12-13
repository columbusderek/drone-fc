"""Render a board JSON to a print-ready picture at true scale (for a paper-on-glass backup board).

  python tools/make_board.py configs/board_print_letter.json board.pdf --dpi 600     # or .png

Print at 100 % (no "fit to page"), then MEASURE the printed square size and put it in the JSON
with "verified": true. Printers scale by a fraction of a percent, which matters at 0.2 %.
"""
import argparse
import sys
import zlib
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

import cv2  # noqa: E402

from p6v.board import BoardSpec, render  # noqa: E402


def write_pdf(path, img, dpi, page=(792, 612)):
    """Grey picture centred at true scale on one page (points; US Letter, landscape)."""
    h, w = img.shape
    W, H = w * 72 / dpi, h * 72 / dpi
    if W > page[0] or H > page[1]:
        raise SystemExit(f'{W / 72:.2f} x {H / 72:.2f} in does not fit the page')
    draw = f'{W:.4f} 0 0 {H:.4f} {(page[0] - W) / 2:.4f} {(page[1] - H) / 2:.4f} cm /I Do'.encode()
    data = zlib.compress(img.tobytes(), 9)
    objs = [b'<</Type/Catalog/Pages 2 0 R/ViewerPreferences<</PrintScaling/None>>>>',
            b'<</Type/Pages/Kids[3 0 R]/Count 1>>',
            f'<</Type/Page/Parent 2 0 R/MediaBox[0 0 {page[0]} {page[1]}]/Contents 4 0 R'
            f'/Resources<</XObject<</I 5 0 R>>>>>>'.encode(),
            b'<</Length %d>>stream\n%s\nendstream' % (len(draw), draw),
            b'<</Type/XObject/Subtype/Image/Width %d/Height %d/ColorSpace/DeviceGray/BitsPerComponent 8'
            b'/Filter/FlateDecode/Length %d>>stream\n%s\nendstream' % (w, h, len(data), data)]
    out, at = b'%PDF-1.4\n', []
    for k, o in enumerate(objs):
        at.append(len(out))
        out += b'%d 0 obj\n%s\nendobj\n' % (k + 1, o)
    xref = len(out)
    out += b'xref\n0 6\n0000000000 65535 f \n' + b''.join(b'%010d 00000 n \n' % a for a in at)
    Path(path).write_bytes(out + b'trailer<</Size 6/Root 1 0 R>>\nstartxref\n%d\n%%%%EOF\n' % xref)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('board')
    ap.add_argument('out', help='.png or .pdf')
    ap.add_argument('--margin-mm', type=float, default=10)
    ap.add_argument('--dpi', type=int, default=600)
    a = ap.parse_args()
    spec = BoardSpec.load(a.board)
    img, _, ppm = render(spec, a.dpi / 0.0254, margin_m=a.margin_mm / 1000)
    write_pdf(a.out, img, a.dpi) if a.out.endswith('.pdf') else cv2.imwrite(a.out, img)
    w, h = spec.size_m()
    print(f'{a.out}: {img.shape[1]}x{img.shape[0]} px at {a.dpi} dpi = '
          f'{img.shape[1] / a.dpi * 25.4:.1f} x {img.shape[0] / a.dpi * 25.4:.1f} mm '
          f'(board {w * 1000:.1f} x {h * 1000:.1f} mm + {a.margin_mm:g} mm margin). Print at 100 %.')


if __name__ == '__main__':
    main()
