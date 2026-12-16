"""FC rev A placement plan, 40 x 60 mm: checks clearances and draws hw/kicad/fc_rev_a_placement.svg.

Coordinates in mm, origin at the centre of the 30.5 mm hole square (= board centre), X right,
Y forward (top view). Sizes are the KiCad courtyards of the footprints in design.py. Bottom-side
parts are given as seen through the board from the top, so both sides share one frame.

Run: python -I hw/kicad/gen/placement.py   (prints any clash, writes the SVG)
"""
from pathlib import Path

W, L = 40.0, 60.0            # board width (X) and length (Y)
CHAMFER = 3.0
HOLE = 15.25                 # hole centres at (+-HOLE, +-HOLE)
DRILL, RING = 4.0, 3.5       # drill dia, grommet keep-out radius
EDGE_OVERHANG_OK = {'USB-C': 1.3}
LEFT_LABEL = {'LDO'}                # small parts labelled on their left   # connectors whose courtyard may pass the board edge (mm)

# name, side, centre x, centre y, width (X), height (Y), kind, note
P = [
    # top side: connectors (mating face at the edge)
    ('J_SYNC', 'top', -7.5, 26.8, 17.0, 6.4, 'conn', 'GH-10'),
    ('J_JET', 'top', 9.5, 26.8, 12.0, 6.4, 'conn', 'GH-6'),
    ('J_ESC', 'bot', -16.7, 5.6, 6.6, 11.8, 'conn', 'SH-8'),   # underside, same way up as the V50A's socket (folded harness)
    ('USB-C', 'top', -15.4, -6.3, 9.4, 10.6, 'conn', ''),
    ('J_RID', 'top', -16.8, 6.35, 6.4, 9.5, 'conn', 'GH-4'),   # left, above J_ESC (which is on the bottom)
    ('J_GPS', 'top', 9.5, -26.8, 12.0, 6.4, 'conn', 'GH-6'),   # rear: the microSD's locating holes need the right edge to itself
    ('J_RC', 'top', -11.0, -26.8, 9.5, 6.4, 'conn', 'GH-4'),
    ('J_VJET', 'top', -1.5, -26.8, 7.0, 6.4, 'conn', 'GH-2'),
    ('5V', 'top', 12.5, -21.6, 4.0, 4.0, 'power', 'pad'),
    ('GND', 'top', 17.0, -21.6, 4.0, 4.0, 'power', 'pad'),
    # top side: chips and controls
    ('IMU keep-out', 'top', 0.0, 0.0, 6.0, 5.0, 'keepout', ''),
    ('IMU', 'top', 0.0, 0.0, 3.7, 5.2, 'imu', 'BMI088'),
    ('LDO', 'top', -5.6, 0.0, 4.1, 3.4, 'power', 'TPS7A20'),
    ('MCU', 'top', 0.0, 12.75, 17.5, 17.5, 'ic', 'LQFP100'),
    ('Y1', 'top', -11.1, 9.5, 4.2, 3.5, 'ic', '8 MHz'),
    ('baro', 'top', -15.0, 21.2, 2.6, 2.6, 'ic', 'BMP581'),
    ('SWD', 'top', -6.0, -9.0, 7.0, 4.0, 'conn', 'TC2030'),
    ('BOOT', 'top', 5.0, -8.6, 7.5, 5.6, 'conn', ''),
    ('RST', 'top', 5.0, -15.0, 7.5, 5.6, 'conn', ''),
    ('IMU header (DNP)', 'top', -2.05, -21.4, 23.9, 3.5, 'conn', '1x9 2.54'),
    # bottom side
    ('microSD', 'bot', 12.0, 0.0, 16.0, 17.2, 'conn', 'card out right'),
    ('Power', 'bot', 10.5, -24.0, 14.0, 9.0, 'power', 'TVS, ideal diode, buck'),
    ('IMU test pads', 'bot', -3.0, -6.0, 10.0, 2.0, 'conn', '9 x 1 mm'),
    ('USBLC6', 'bot', -12.0, -6.3, 4.1, 3.4, 'ic', 'USB ESD'),
    ('BUZ', 'bot', -8.0, -16.0, 4.0, 2.5, 'conn', 'pads'),
]


def rect(p):
    _, _, x, y, w, h, *_ = p
    return x - w / 2, y - h / 2, x + w / 2, y + h / 2


def overlap(a, b):
    return a[0] < b[2] and b[0] < a[2] and a[1] < b[3] and b[1] < a[3]


def rect_circle(r, cx, cy, rad):
    nx, ny = min(max(cx, r[0]), r[2]), min(max(cy, r[1]), r[3])
    return (nx - cx) ** 2 + (ny - cy) ** 2 < rad ** 2


def check():
    errs = []
    holes = [(sx * HOLE, sy * HOLE) for sx in (-1, 1) for sy in (-1, 1)]
    for p in P:
        r = rect(p)
        over = EDGE_OVERHANG_OK.get(p[0], 0.0)
        if r[0] < -W / 2 - over or r[2] > W / 2 + over or r[1] < -L / 2 - over or r[3] > L / 2 + over:
            errs.append(f'{p[0]} off the board')
        for cx, cy in [(sx * W / 2, sy * L / 2) for sx in (-1, 1) for sy in (-1, 1)]:
            # corner chamfer: the 45 deg cut removes points with |dx| + |dy| < CHAMFER from the corner
            px, py = (r[0] if cx < 0 else r[2]), (r[1] if cy < 0 else r[3])
            if abs(px - cx) + abs(py - cy) < CHAMFER - 1e-9 and abs(px - cx) <= CHAMFER and abs(py - cy) <= CHAMFER:
                errs.append(f'{p[0]} in the corner chamfer')
        for cx, cy in holes:
            if rect_circle(r, cx, cy, RING):
                errs.append(f'{p[0]} inside the grommet ring at ({cx:+.2f}, {cy:+.2f})')
    for i, a in enumerate(P):
        for b in P[i + 1:]:
            if a[1] != b[1] or 'keepout' in (a[6], b[6]) and {a[0], b[0]} == {'IMU', 'IMU keep-out'}:
                continue
            if overlap(rect(a), rect(b)):
                errs.append(f'{a[0]} overlaps {b[0]} ({a[1]})')
    return errs


def area_fill():
    used = sum((p[4] * p[5]) for p in P if p[6] != 'keepout')
    return used


FILL = {'conn': ('#F1EFE8', '#5F5E5A'), 'ic': ('#EEEDFE', '#534AB7'), 'imu': ('#EEEDFE', '#534AB7'),
        'power': ('#FAEEDA', '#854F0B'), 'keepout': ('none', '#5F5E5A')}


def svg():
    s, gap, m = 8.0, 90.0, 40.0                      # px per mm, gap between the two views, margin
    bw, bl = W * s, L * s
    width, height = 2 * bw + gap + 2 * m, bl + 2 * m + 70
    out = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {width:.0f} {height:.0f}" '
           f'font-family="sans-serif" font-size="11">',
           f'<rect width="100%" height="100%" fill="white"/>']
    for k, (side, title) in enumerate((('top', 'Top side'), ('bot', 'Bottom side, seen through from the top'))):
        ox, oy = m + k * (bw + gap), m + 20
        X = lambda x: ox + (x + W / 2) * s
        Y = lambda y: oy + (L / 2 - y) * s
        out.append(f'<text x="{ox + bw / 2:.1f}" y="{oy - 12:.1f}" text-anchor="middle" font-size="14">{title}</text>')
        c = CHAMFER
        pts = [(-W/2 + c, L/2), (W/2 - c, L/2), (W/2, L/2 - c), (W/2, -L/2 + c), (W/2 - c, -L/2), (-W/2 + c, -L/2),
               (-W/2, -L/2 + c), (-W/2, L/2 - c)]
        out.append('<polygon points="' + ' '.join(f'{X(x):.1f},{Y(y):.1f}' for x, y in pts)
                   + '" fill="#E1F5EE" stroke="#0F6E56" stroke-width="1.2"/>')
        for sx in (-1, 1):
            for sy in (-1, 1):
                out.append(f'<circle cx="{X(sx*HOLE):.1f}" cy="{Y(sy*HOLE):.1f}" r="{RING*s:.1f}" fill="none" '
                           f'stroke="#888780" stroke-dasharray="3 3"/>')
                out.append(f'<circle cx="{X(sx*HOLE):.1f}" cy="{Y(sy*HOLE):.1f}" r="{DRILL/2*s:.1f}" fill="white" stroke="#444441"/>')
        for p in P:
            if p[1] != side:
                continue
            x0, y0, x1, y1 = rect(p)
            f, st = FILL[p[6]]
            dash = ' stroke-dasharray="4 3"' if p[6] == 'keepout' else ''
            out.append(f'<rect x="{X(x0):.1f}" y="{Y(y1):.1f}" width="{(x1-x0)*s:.1f}" height="{(y1-y0)*s:.1f}" '
                       f'fill="{f}" stroke="{st}" stroke-width="0.8"{dash}/>')
            if p[6] == 'keepout':
                continue
            small = (x1 - x0) * s < 6 * len(p[0]) + 4
            tx, ty = X(p[2]), Y(p[3])
            if small and p[0] in LEFT_LABEL:
                out.append(f'<text x="{X(x0) - 3:.1f}" y="{ty + 4:.1f}" text-anchor="end" fill="#2C2C2A">{p[0]}</text>')
            elif small:   # label beside the part
                out.append(f'<text x="{X(x1) + 3:.1f}" y="{ty + 4:.1f}" fill="#2C2C2A">{p[0]}</text>')
            else:
                out.append(f'<text x="{tx:.1f}" y="{ty + (0 if p[7] else 4):.1f}" text-anchor="middle" fill="#2C2C2A">{p[0]}</text>')
                if p[7] and (y1 - y0) * s > 26 and (x1 - x0) * s > 6 * len(p[7]):
                    out.append(f'<text x="{tx:.1f}" y="{ty + 13:.1f}" text-anchor="middle" fill="#5F5E5A" font-size="10">{p[7]}</text>')
        out.append(f'<text x="{ox + bw / 2:.1f}" y="{oy + bl + 18:.1f}" text-anchor="middle" fill="#5F5E5A">'
                   f'{W:.0f} x {L:.0f} mm, holes on a 30.5 mm square, front up</text>')
    out.append(f'<text x="{width/2:.1f}" y="{height - 14:.1f}" text-anchor="middle" fill="#5F5E5A">'
               'Gray connectors and controls, purple chips, amber power. Dashed: grommet keep-out and IMU keep-out. '
               'Sizes are KiCad courtyards.</text>')
    out.append('</svg>')
    return '\n'.join(out)


if __name__ == '__main__':
    errs = check()
    print('\n'.join(errs) if errs else 'no clashes')
    holes_area = 2 * 4 * 3.14159 * RING ** 2
    avail = 2 * (W * L - 2 * CHAMFER ** 2) - holes_area
    print(f'planned courtyards {area_fill():.0f} mm2 of {avail:.0f} mm2 (both sides, after rings)')
    out = Path(__file__).resolve().parents[1] / 'fc_rev_a_placement.svg'
    out.write_text(svg(), encoding='utf-8')
    print('wrote', out)
