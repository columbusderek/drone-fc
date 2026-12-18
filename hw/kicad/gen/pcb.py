"""Build fc_rev_a.kicad_pcb from the KiCad netlist: outline, footprints, nets, placement.

Run with KiCad's Python (it has pcbnew):
  "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" hw\\kicad\\gen\\pcb.py
after exporting the netlist (hw/kicad/fc_rev_a.net). Coordinates follow placement.py: mm, origin at
the board centre, X right, Y forward; KiCad's Y points down, so ky = CY - y.
"""
import math
import sys
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from sexpr import parse, find, first          # noqa: E402
import placement as PL                        # noqa: E402
from passives import RULES                    # noqa: E402

ROOT = HERE.parent
PRJ = ROOT / 'fc_rev_a'
STD = Path(r'C:/Program Files/KiCad/10.0/share/kicad/footprints')
CX, CY = 100.0, 100.0
MM = pcbnew.FromMM


def V(x, y):
    """placement coords (mm) -> KiCad position."""
    return pcbnew.VECTOR2I(MM(CX + x), MM(CY - y))


def mm(v):
    return pcbnew.ToMM(v)


# ------------------------------------------------------------------ netlist
def read_netlist():
    net = parse((ROOT / 'fc_rev_a.net').read_text(encoding='utf-8'))
    comps = {}
    for c in find(first(net, 'components'), 'comp'):
        ref = str(first(c, 'ref')[1])
        sp = first(c, 'sheetpath')
        comps[ref] = dict(value=str(first(c, 'value')[1]), footprint=str(first(c, 'footprint')[1]),
                          sheet_ts=str(first(sp, 'tstamps')[1]) if sp else '/',
                          ts=str(first(c, 'tstamps')[1]) if first(c, 'tstamps') else '', pads={})
    for n in find(first(net, 'nets'), 'net'):
        name = str(first(n, 'name')[1])
        for nd in find(n, 'node'):
            comps[str(first(nd, 'ref')[1])]['pads'].setdefault(str(first(nd, 'pin')[1]), name)
    return comps


# ------------------------------------------------------------------ geometry helpers
def crtyd_box(fp):
    """Courtyard bounding box (x0, y0, x1, y1) in KiCad mm, from F/B.CrtYd graphics (pads as fallback)."""
    xs, ys = [], []
    for g in fp.GraphicalItems():
        if g.GetLayer() in (pcbnew.F_CrtYd, pcbnew.B_CrtYd):
            b = g.GetBoundingBox()
            xs += [mm(b.GetLeft()), mm(b.GetRight())]
            ys += [mm(b.GetTop()), mm(b.GetBottom())]
    if not xs:
        for p in fp.Pads():
            b = p.GetBoundingBox()
            xs += [mm(b.GetLeft()), mm(b.GetRight())]
            ys += [mm(b.GetTop()), mm(b.GetBottom())]
    return min(xs), min(ys), max(xs), max(ys)


def fab_box(fp):
    xs, ys = [], []
    for g in fp.GraphicalItems():
        if g.GetLayer() in (pcbnew.F_Fab, pcbnew.B_Fab) and g.GetClass() == 'PCB_SHAPE':
            b = g.GetBoundingBox()
            xs += [mm(b.GetLeft()), mm(b.GetRight())]
            ys += [mm(b.GetTop()), mm(b.GetBottom())]
    return (min(xs), min(ys), max(xs), max(ys)) if xs else crtyd_box(fp)


def pad_box(fp):
    xs, ys = [], []
    for p in fp.Pads():
        b = p.GetBoundingBox()
        xs += [mm(b.GetLeft()), mm(b.GetRight())]
        ys += [mm(b.GetTop()), mm(b.GetBottom())]
    return min(xs), min(ys), max(xs), max(ys)


def move_box_centre_to(fp, x, y, box=crtyd_box):
    x0, y0, x1, y1 = box(fp)
    p = fp.GetPosition()
    dx, dy = CX + x - (x0 + x1) / 2, CY - y - (y0 + y1) / 2
    fp.SetPosition(pcbnew.VECTOR2I(p.x + MM(dx), p.y + MM(dy)))


def signal_pads(fp):
    return [p for p in fp.Pads() if p.GetNumber() and p.GetNumber()[0].isdigit() or
            (p.GetNumber()[:1] in 'AB' and p.GetNumber()[1:].isdigit())]


def facing(fp):
    """Unit direction (KiCad axes), perpendicular to the row through pins 1 and 2 (A1/A4 on USB-C),
    from that row towards the footprint origin = the mating side."""
    pads = {p.GetNumber(): p.GetPosition() for p in fp.Pads()}
    a, b = (pads['1'], pads['2']) if '1' in pads else (pads['A1'], pads['A4'])
    ax, ay, bx, by = mm(a.x), mm(a.y), mm(b.x), mm(b.y)
    o = fp.GetPosition()
    ux, uy = bx - ax, by - ay
    n = (ux * ux + uy * uy) ** 0.5
    ux, uy = ux / n, uy / n
    vx, vy = mm(o.x) - ax, mm(o.y) - ay
    t = vx * ux + vy * uy
    dx, dy = vx - t * ux, vy - t * uy
    m = max(abs(dx), abs(dy))
    return (round(dx / m), round(dy / m))


def flip(fp):
    try:
        fp.Flip(fp.GetPosition(), pcbnew.FLIP_DIRECTION_LEFT_RIGHT)
    except (AttributeError, TypeError):
        fp.Flip(fp.GetPosition(), False)


# ------------------------------------------------------------------ board
def outline(board):
    w, l, c = PL.W, PL.L, PL.CHAMFER
    pts = [(-w/2 + c, l/2), (w/2 - c, l/2), (w/2, l/2 - c), (w/2, -l/2 + c), (w/2 - c, -l/2),
           (-w/2 + c, -l/2), (-w/2, -l/2 + c), (-w/2, l/2 - c)]
    for a, b in zip(pts, pts[1:] + pts[:1]):
        s = pcbnew.PCB_SHAPE(board)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(V(*a))
        s.SetEnd(V(*b))
        s.SetLayer(pcbnew.Edge_Cuts)
        s.SetWidth(MM(0.05))
        board.Add(s)


EDGE = {  # placement name -> (ref, edge)  edge: outward direction in placement coords
    'J_SYNC': ('J10', (0, 1)), 'J_JET': ('J9', (0, 1)), 'J_ESC': ('J5', (-1, 0)), 'USB-C': ('J2', (-1, 0)),
    'J_GPS': ('J6', (0, -1)), 'J_RID': ('J8', (-1, 0)), 'J_RC': ('J7', (0, -1)), 'J_VJET': ('J11', (0, -1)),
    'microSD': ('J4', (1, 0)),
}
ROTATE = {'J3': 90, 'U6': 90}   # header lies along X; IMU long side along Y (axes stay on board X/Y)
BODY = {  # placement name -> ref, placed by courtyard centre
    '5V': 'TP2', 'GND': 'TP3', 'IMU': 'U6', 'LDO': 'U5', 'MCU': 'U1', 'Y1': 'Y1', 'baro': 'U7', 'SWD': 'J1',
    'BOOT': 'SW2', 'RST': 'SW1', 'IMU header (DNP)': 'J3', 'USBLC6': 'U3',
}


def place_edge(fp, name, out, side, cx, cy):
    """Rotate so the mating face points `out`, push the body to the board edge."""
    want = (out[0], -out[1])                          # placement -> KiCad axes
    for deg in (0, 90, 180, 270):
        fp.SetOrientationDegrees(deg)
        if facing(fp) == want:
            break
    else:
        raise RuntimeError(f'{name}: no orientation faces {out}')
    over = PL.EDGE_OVERHANG_OK.get(name, 0.0)
    if name == 'microSD':
        over = 0.0
    x0, y0, x1, y1 = fab_box(fp)
    # keep copper 0.45 mm inside the edge even if that insets the body a little
    px0, py0, px1, py1 = pad_box(fp)
    if out[0] > 0:
        x1 = max(x1 - over, px1 + 0.45) + over
    elif out[0] < 0:
        x0 = min(x0 + over, px0 - 0.45) - over
    elif out[1] > 0:
        y0 = min(y0 + over, py0 - 0.45) - over
    else:
        y1 = max(y1 - over, py1 + 0.45) + over
    p = fp.GetPosition()
    if out[0]:
        edge_k = CX + out[0] * PL.W / 2
        cur = x1 if out[0] > 0 else x0
        dx = edge_k + out[0] * over - cur
        dy = (CY - cy) - (y0 + y1) / 2
    else:
        edge_k = CY - out[1] * PL.L / 2
        cur = y0 if out[1] > 0 else y1
        dy = edge_k - out[1] * over - cur
        dx = (CX + cx) - (x0 + x1) / 2
    fp.SetPosition(pcbnew.VECTOR2I(p.x + MM(dx), p.y + MM(dy)))



# ------------------------------------------------------------------ planes and keep-outs
def _poly(zone, pts):
    o = zone.Outline()
    o.NewOutline()
    for x, y in pts:
        v = V(x, y)
        o.Append(v.x, v.y)


def _rect(x0, y0, x1, y1):
    return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]


def board_poly(inset=0.0):
    w, l, c = PL.W / 2 - inset, PL.L / 2 - inset, PL.CHAMFER
    return [(-w + c, l), (w - c, l), (w, l - c), (w, -l + c), (w - c, -l), (-w + c, -l), (-w, -l + c), (-w, l - c)]


def plane(board, netname, layer, priority=0):
    z = pcbnew.ZONE(board)
    z.SetLayer(layer)
    z.SetNet(board.FindNet(netname))
    z.SetAssignedPriority(priority)
    z.SetMinThickness(MM(0.2))
    z.SetLocalClearance(MM(0.25))
    z.SetPadConnection(pcbnew.ZONE_CONNECTION_THERMAL)
    z.SetThermalReliefGap(MM(0.25))
    z.SetThermalReliefSpokeWidth(MM(0.3))
    _poly(z, board_poly(0.3))
    board.Add(z)
    return z


def keepout(board, name, layers, pts, tracks=True, vias=True, fills=False):
    z = pcbnew.ZONE(board)
    z.SetIsRuleArea(True)
    z.SetZoneName(name)
    ls = pcbnew.LSET()
    for l in layers:
        ls.AddLayer(l)
    z.SetLayerSet(ls)
    z.SetDoNotAllowTracks(tracks)
    z.SetDoNotAllowVias(vias)
    z.SetDoNotAllowPads(False)
    z.SetDoNotAllowFootprints(False)
    z.SetDoNotAllowZoneFills(fills)
    _poly(z, pts)
    board.Add(z)


def holes():
    return [V(sx * PL.HOLE, sy * PL.HOLE) for sx in (-1, 1) for sy in (-1, 1)]


def grommet_rings(board):
    """5.1: no pour under the grommet flanges (ripup.py keeps tracks and vias out, CHASSIS excepted)."""
    if any(z.GetZoneName() == 'GROMMET' for z in board.Zones()):
        return
    for sx in (-1, 1):
        for sy in (-1, 1):
            pts = [((sx * PL.HOLE) + PL.RING / math.cos(math.pi / 32) * math.cos(math.pi * k / 16),
                    (sy * PL.HOLE) + PL.RING / math.cos(math.pi / 32) * math.sin(math.pi * k / 16)) for k in range(32)]
            keepout(board, 'GROMMET', [pcbnew.F_Cu, pcbnew.B_Cu], pts, tracks=False, vias=False, fills=True)


def planes_and_keepouts(board, fps):
    grommet_rings(board)
    plane(board, 'GND', pcbnew.In1_Cu)
    plane(board, '3V3', pcbnew.In2_Cu)
    cu4 = [pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu]
    # IMU (5.2 rule 1): no vias in the keep-out, nothing on the bottom under it, no foreign track under the chip
    keepout(board, 'IMU_KO_vias', cu4, _rect(-2.2, -2.5, 2.2, 2.5), tracks=False, vias=True)
    keepout(board, 'IMU_KO_bottom', [pcbnew.B_Cu], _rect(-2.2, -2.5, 2.2, 2.5))
    keepout(board, 'IMU_under_chip', [pcbnew.F_Cu], _rect(-0.85, -1.6, 0.85, 1.6))
    # BMP581: no vias or traces under the sensor (Bosch handling guide)
    b = fps['U7'].GetPosition()
    bx, by = mm(b.x) - CX, CY - mm(b.y)
    keepout(board, 'BARO_vias', cu4, _rect(bx - 1.1, by - 1.1, bx + 1.1, by + 1.1), tracks=False, vias=True)
    keepout(board, 'BARO_under', [pcbnew.F_Cu], _rect(bx - 0.45, by - 0.45, bx + 0.45, by + 0.45))
    # crystal (5.2 rule 5): no traces under it on the far side
    yb = crtyd_box(fps['Y1'])
    keepout(board, 'XTAL_under', [pcbnew.B_Cu],
            _rect(yb[0] - CX, CY - yb[3], yb[2] - CX, CY - yb[1]), tracks=True, vias=True)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())


def build():
    comps = read_netlist()
    board = pcbnew.BOARD()
    board.SetCopperLayerCount(4)
    nets = {}
    for c in comps.values():
        for n in c['pads'].values():
            if n not in nets:
                nets[n] = pcbnew.NETINFO_ITEM(board, n)
                board.Add(nets[n])
    fps = {}
    for ref, c in sorted(comps.items()):
        lib, name = c['footprint'].split(':')
        path = PRJ / 'fc_rev_a.pretty' if lib == 'fc_rev_a' else STD / f'{lib}.pretty'
        fp = pcbnew.FootprintLoad(str(path), name)
        fp.SetFPID(pcbnew.LIB_ID(lib, name))
        fp.SetReference(ref)
        fp.SetValue(c['value'])
        if c['ts']:
            fp.SetPath(pcbnew.KIID_PATH(c['sheet_ts'] + c['ts']))
        for p in fp.Pads():
            n = c['pads'].get(p.GetNumber())
            if n:
                p.SetNet(nets[n])
        fp.SetPosition(V(0, 0))
        board.Add(fp)
        fps[ref] = fp
    outline(board)
    sides = {p[0]: p[1] for p in PL.P}
    centre = {p[0]: (p[2], p[3]) for p in PL.P}
    sizes = {p[0]: (p[4], p[5]) for p in PL.P}
    for name, (ref, out) in EDGE.items():
        fp = fps[ref]
        if sides[name] == 'bot':
            flip(fp)
        place_edge(fp, name, out, sides[name], *centre[name])
    for name, ref in BODY.items():
        fp = fps[ref]
        if sides[name] == 'bot':
            flip(fp)
        fp.SetOrientationDegrees(ROTATE.get(ref, 0))
        move_box_centre_to(fp, *centre[name])
        b = crtyd_box(fp)
        pw, ph = sizes[name]
        if abs((b[2] - b[0]) - pw) > 0.5 or abs((b[3] - b[1]) - ph) > 0.5:
            print(f'note: {name} courtyard {b[2]-b[0]:.1f} x {b[3]-b[1]:.1f}, plan {pw} x {ph}')
    for i, (sx, sy) in enumerate([(-1, 1), (1, 1), (-1, -1), (1, -1)]):
        fps[f'H{i+1}'].SetPosition(V(sx * PL.HOLE, sy * PL.HOLE))
    placed = set(EDGE[n][0] for n in EDGE) | set(BODY.values()) | {'H1', 'H2', 'H3', 'H4'}
    from passives import place_all
    place_all(board, fps, comps, placed, V, crtyd_box, flip)
    planes_and_keepouts(board, fps)
    out = PRJ / 'fc_rev_a.kicad_pcb'
    board.Save(str(out))
    print('saved', out)
    import rules                  # saving rewrites the project file with defaults: re-apply ours
    rules.main()
    # report the J_ESC pin-1 end (must be the rear, larger KiCad y, to match the V50A)
    j5 = {p.GetNumber(): p.GetPosition() for p in fps['J5'].Pads()}
    print('J_ESC pin 1 at y', round(CY - mm(j5['1'].y), 2), ', pin 8 at y', round(CY - mm(j5['8'].y), 2),
          '(placement Y, forward +)')
    return board


if __name__ == '__main__':
    build()
