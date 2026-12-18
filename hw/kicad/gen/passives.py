"""Placement of the small parts: each goes next to the pin it serves (its anchor).

A rule is ref -> (anchor, side):
  anchor = ('pad', REF)          the pad of REF that shares a (non-GND) net with this part
           ('rr', REF)           as 'pad', but each part of the rule group takes a different pad (decoupling)
           ('pos', x, y)         a fixed point in placement coordinates
  side   = 'top' or 'bot'
The search tries positions on growing rings around the anchor and all four orientations, keeps
courtyards apart (0.15 mm), out of the grommet rings, the IMU keep-out (both sides) and 0.4 mm inside
the board edge, and picks the fit whose anchor-net pad lands closest to the anchor.
"""
import math

import pcbnew

import placement as PL

RULES = {}


def rule(refs, anchor, side):
    for r in refs.split():
        RULES[r] = (anchor, side)


# MCU: decoupling under its pins on the bottom; crystal caps by the crystal on top
rule('C1 C2 C3 C4 C5 C6', ('rr', 'U1'), 'bot')
rule('C7 C8 C9 C10 C11 FB1 C12 R1 TP1 R11 R12 C21 R21', ('pad', 'U1'), 'bot')
rule('R28 R30 R32 R34', ('pad', 'U1'), 'bot')            # DShot 47R at the MCU
rule('C13 C14', ('pad', 'Y1'), 'top')
rule('D1', ('pos', 10.5, -11.0), 'top')
rule('D2', ('pos', 10.5, -13.2), 'top')
rule('R2', ('pad', 'D1'), 'top')                 # LED resistors beside their LEDs
rule('R3', ('pad', 'D2'), 'top')
# Power section, bottom rear right, under the J_PWR pads
rule('U4', ('pos', 7.0, -24.5), 'bot')
rule('L1 C19 R9 R10', ('pad', 'U4'), 'bot')
rule('C20', ('pad', 'L1'), 'bot')
rule('U2', ('pos', 12.5, -24.0), 'bot')
rule('D3', ('pad', 'TP2'), 'bot')
rule('C15 C16 R4 C17 C18', ('pad', 'U2'), 'bot')
# USB, next to the receptacle on the bottom
rule('D4 R5 R6 R7 R8', ('pad', 'J2'), 'bot')
# Buzzer
rule('TP4', ('pos', -9.5, -16.5), 'bot')
rule('TP5', ('pos', -6.5, -16.5), 'bot')
rule('Q1 D5', ('pad', 'TP5'), 'bot')
rule('R13 R14', ('pad', 'Q1'), 'bot')
# 5 V outputs to the connectors
rule('F1', ('pad', 'J6'), 'bot')
rule('F2', ('pad', 'J8'), 'bot')
rule('R15', ('pad', 'H3'), 'bot')
# IMU and its supply, top side next to it
rule('C22 C23 R16', ('pad', 'U5'), 'top')
rule('C24 C25 C26', ('rr', 'U6'), 'top')
rule('R17 R18 R19', ('pad', 'U6'), 'top')
for i, r in enumerate('TP6 TP7 TP8 TP9 TP10 TP11 TP12 TP13 TP14'.split()):
    rule(r, ('pos', -8.0 + 1.6 * i, -5.6), 'bot')
# Baro
rule('C27 C28 R20', ('pad', 'U7'), 'top')
# microSD
rule('C29 C30 R22 R23 R24 R25 R26 R27', ('pad', 'J4'), 'bot')
# ESD arrays at the field-plugged connectors (GPS, receiver, Remote ID), under the connector
rule('R29 R31 R33 R35 R36 R38', ('pad', 'J5'), 'bot')
rule('R37 C31', ('pad', 'R36'), 'bot')
rule('C32', ('pad', 'R38'), 'bot')
rule('U8 U9 R39 R40', ('pad', 'J6'), 'bot')
rule('TP15', ('pos', 11.5, -12.5), 'bot')       # GPS PPS wire pad, near J_GPS
rule('D6', ('pad', 'TP15'), 'bot')
rule('U10', ('pad', 'J7'), 'bot')
rule('U11', ('pad', 'J8'), 'bot')
rule('R41 R42', ('pad', 'J10'), 'bot')
rule('R43', ('pad', 'J11'), 'bot')
rule('R44 C33', ('pad', 'R43'), 'bot')

GAP = 0.15
EDGE_MARGIN = 0.4
BOTH_SIDES = {'J3'}            # through-hole: blocks both sides


def _mm(v):
    return pcbnew.ToMM(v)


class Board:
    def __init__(self, V, crtyd_box):
        self.V, self.box = V, crtyd_box
        self.occ = {'top': [], 'bot': []}

    def to_pl(self, kx, ky):
        return kx - 100.0, 100.0 - ky

    def add(self, fp, side):
        b = self.box(fp)
        for s in (('top', 'bot') if fp.GetReference() in BOTH_SIDES else (side,)):
            self.occ[s].append((fp.GetReference(), b))
        other = 'bot' if side == 'top' else 'top'
        for p in fp.Pads():                      # drilled pads and holes reach the other side
            if p.GetDrillSize().x > 0:
                q = p.GetBoundingBox()
                self.occ[other].append((fp.GetReference(), (_mm(q.GetLeft()) - 0.2, _mm(q.GetTop()) - 0.2,
                                                            _mm(q.GetRight()) + 0.2, _mm(q.GetBottom()) + 0.2)))

    def ok(self, b, side):
        x0, y0, x1, y1 = b
        # board edge (KiCad coords, centre 100,100) incl. chamfer
        hw, hl, c = PL.W / 2 - EDGE_MARGIN, PL.L / 2 - EDGE_MARGIN, PL.CHAMFER
        for kx, ky in ((x0, y0), (x1, y0), (x0, y1), (x1, y1)):
            px, py = self.to_pl(kx, ky)
            if abs(px) > hw or abs(py) > hl:
                return False
            if abs(px) + abs(py) > PL.W / 2 + PL.L / 2 - c - EDGE_MARGIN * 1.5:
                return False
        px0, py1 = self.to_pl(x0, y0)
        px1, py0 = self.to_pl(x1, y1)
        r = (px0, py0, px1, py1)
        for sx in (-1, 1):
            for sy in (-1, 1):
                if PL.rect_circle(r, sx * PL.HOLE, sy * PL.HOLE, PL.RING):
                    return False
        if PL.overlap(r, (-3.0, -2.5, 3.0, 2.5)):            # IMU clear zone, both sides (wider than pcb.py's no-via zone)
            return False
        for _, o in self.occ[side]:
            if x0 < o[2] + GAP and o[0] < x1 + GAP and y0 < o[3] + GAP and o[1] < y1 + GAP:
                return False
        return True


def anchor_point(spec, fp, fps, comps, used):
    kind = spec[0]
    if kind == 'pos':
        return spec[1], spec[2], None
    aref = spec[1]
    mine = {n for n in comps[fp.GetReference()]['pads'].values()}
    cands = [p for p in fps[aref].Pads() if p.GetNetname() in mine and p.GetNetname() != 'GND']
    if not cands:
        cands = [p for p in fps[aref].Pads() if p.GetNetname() in mine]
    if kind == 'rr':
        free = [p for p in cands if (aref, p.GetNumber()) not in used]
        cands = free or cands
    p = cands[0]
    used.add((aref, p.GetNumber()))
    q = p.GetPosition()
    return _mm(q.x) - 100.0, 100.0 - _mm(q.y), p.GetNetname()


def place_all(board, fps, comps, placed, V, crtyd_box, flip):
    B = Board(V, crtyd_box)
    for ref, fp in fps.items():
        if ref in placed:
            B.add(fp, 'bot' if fp.IsFlipped() else 'top')
    B.occ['bot'].append(('Y1-under', crtyd_box(fps['Y1'])))     # 5.2 rule 5: nothing under the crystal
    used = set()
    missing = [r for r in fps if r not in placed and r not in RULES]
    if missing:
        raise RuntimeError(f'no placement rule for {missing}')
    for ref, (spec, side) in RULES.items():
        fp = fps[ref]
        if side == 'bot' and not fp.IsFlipped():
            flip(fp)
        ax, ay, anet = anchor_point(spec, fp, fps, comps, used)
        # shape of the part per rotation, relative to its courtyard centre (placement axes)
        shapes = []
        for deg in (0, 90, 180, 270):
            fp.SetOrientationDegrees(deg)
            fp.SetPosition(V(0, 0))
            b = crtyd_box(fp)
            cx, cy = (b[0] + b[2]) / 2 - 100.0, 100.0 - (b[1] + b[3]) / 2
            hw, hh = (b[2] - b[0]) / 2, (b[3] - b[1]) / 2
            pads = [(_mm(q.GetPosition().x) - 100.0 - cx, 100.0 - _mm(q.GetPosition().y) - cy)
                    for q in fp.Pads() if anet and q.GetNetname() == anet]
            shapes.append((deg, cx, cy, hw, hh, pads))
        best, first_r, r = None, None, 0.0
        while r < 14.0 and (first_r is None or r <= first_r + 0.8):
            n = max(1, int(2 * math.pi * r / 0.25))
            for k in range(n):
                t = 2 * math.pi * k / n
                x, y = ax + r * math.cos(t), ay + r * math.sin(t)
                for deg, cx, cy, hw, hh, pads in shapes:
                    kb = (100.0 + x - hw, 100.0 - y - hh, 100.0 + x + hw, 100.0 - y + hh)
                    if not B.ok(kb, side):
                        continue
                    d = min(math.hypot(x + px - ax, y + py - ay) for px, py in pads) if pads else r
                    if best is None or d < best[0]:
                        best = (d, deg, x - cx, y - cy)
                    if first_r is None:
                        first_r = r
            r += 0.25
        if best is None:
            raise RuntimeError(f'{ref}: no room near its anchor')
        fp.SetOrientationDegrees(best[1])
        fp.SetPosition(V(best[2], best[3]))
        B.add(fp, side)
    print(f'placed {len(RULES)} small parts')
