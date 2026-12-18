"""Finish the routed board for ordering and write the JLCPCB files (KiCad Python):  python fab.py

1. sync: LCSC numbers and the do-not-populate / no-BOM flags from the netlist onto the footprints
2. labels: connector and pin names, board name, forward arrow, then part references, each only where
   it clears pads, holes, other labels, part bodies and the grommet rings; references that do not
   fit are hidden on the silkscreen (the assembly drawing still has them all)
3. files: fab/ gets Gerbers and drill files (zipped), BOM, CPL and the assembly drawing
Does not touch any copper. Stops if DRC finds an error or an open connection.
"""
import csv
import json
import re
import shutil
import subprocess
import sys
import zipfile
from collections import Counter, defaultdict
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import pcb as P                                # noqa: E402
import placement as PL                         # noqa: E402
from sexpr import find, first, parse           # noqa: E402

ROOT = HERE.parent
PCB, SCH = ROOT / 'fc_rev_a' / 'fc_rev_a.kicad_pcb', ROOT / 'fc_rev_a' / 'fc_rev_a.kicad_sch'
FAB, WORK = ROOT / 'fab', ROOT / 'route'
CLI = r'C:/Program Files/KiCad/10.0/bin/kicad-cli.exe'
MM, NM = pcbnew.ToMM, pcbnew.FromMM
REV = 'FC REV A'
PIN_NAMES = {'J5': 'GND BAT M1 M2 M3 M4 CUR TLM', 'J6': '5V TX RX SCL SDA GND', 'J7': '5V GND IBUS SENS',
             'J8': '5V GND TX RX', 'J9': 'GND TX RX CTS RTS GND', 'J10': '5V 3V3 GND TX RX SCL SDA FSY IO1 IO2',
             'J11': '12V GND', 'J3': '3V3 GND SCK MISO MOSI CSA CSG ITG ITA'}
NAMES = {'J5': 'ESC', 'J6': 'GPS', 'J7': 'RC', 'J8': 'RID', 'J9': 'JETSON', 'J10': 'SYNC', 'J11': 'VJET',
         'J2': 'USB', 'J4': 'SD', 'J1': 'SWD', 'TP2': '+5V', 'TP3': 'GND', 'TP4': 'BUZ+', 'TP5': 'BUZ-', 'TP15': 'PPS',
         'SW1': 'RESET', 'SW2': 'BOOT', 'TP6': 'SCK', 'TP7': 'MISO', 'TP8': 'MOSI', 'TP9': 'CSA', 'TP10': 'CSG',
         'TP11': 'ITG', 'TP12': 'ITA', 'TP13': '3V3I', 'TP14': 'GND', 'TP1': 'TLMTX'}
# KiCad zero orientation -> JLCPCB's, per LCSC number: JLCPCB keeps one orientation per part, not per footprint.
# From community tables (JLCKicadTools, Fabrication Toolkit); U2 and the BMP581 from the makers' tape drawings
# (pin 1 in quadrant 2). All still to be checked by eye in JLCPCB's preview before ordering.
ROTATION = {'C730183': 270,                                                     # U1 LQFP-100
            'C3662789': 270, 'C5362283': 270, 'C194919': 90,                     # U2 eFuse, U7 BMP581, U6 BMI088
            'C7519': 180, 'C141836': 180, 'C2862740': 180, 'C55266': 180,       # SOT-23-6 and SOT-23-5
            'C20917': 180, 'C47546': 180,                                       # SOT-23
            'C160407': 180, 'C133065': 180, 'C189895': 180, 'C2683602': 180, 'C54582897': 180,       # JST SH, GH
            'C165948': 180}                                                     # USB-C


# ------------------------------------------------------------------ part info
def sync(board):
    net = parse((ROOT / 'fc_rev_a.net').read_text(encoding='utf-8'))
    for c in find(first(net, 'components'), 'comp'):
        fp = board.FindFootprintByReference(str(first(c, 'ref')[1]))
        fields = {str(first(x, 'name')[1]): (str(x[2]) if len(x) > 2 else '') for x in find(first(c, 'fields') or [], 'field')}
        props = {str(first(x, 'name')[1]) for x in find(c, 'property')}
        if fields.get('LCSC'):
            fp.SetField('LCSC', fields['LCSC'])
            next(x for x in fp.GetFields() if x.GetName() == 'LCSC').SetVisible(False)
        fp.SetDNP('dnp' in props)
        for p in fp.Pads():                          # no solder paste on parts that are not fitted
            if 'dnp' in props and p.GetDrillSize().x == 0:
                ls = p.GetLayerSet()
                ls.RemoveLayer(pcbnew.F_Paste)
                ls.RemoveLayer(pcbnew.B_Paste)
                p.SetLayerSet(ls)
        fp.SetExcludedFromBOM('exclude_from_bom' in props)


# ------------------------------------------------------------------ silkscreen
class Silk:
    def __init__(self, board):
        self.b = board
        self.soft = {0: [], 1: []}                   # part bodies: (ref, box)
        self.hard = {0: [], 1: []}                   # pads, holes, drawn lines, labels
        for f in board.GetFootprints():
            side = int(f.IsFlipped())
            if not f.GetReference().startswith('H'):      # grommet rings are checked as circles
                self.soft[side].append((f.GetReference(), P.crtyd_box(f)))
            for p in f.Pads():
                b = self.box(p.GetBoundingBox(), 0.15)
                for s, mask in ((0, pcbnew.F_Mask), (1, pcbnew.B_Mask)):
                    if p.IsOnLayer(mask) or p.GetDrillSize().x > 0:
                        self.hard[s].append(b)
            for g in f.GraphicalItems():
                if g.GetLayer() in (pcbnew.F_SilkS, pcbnew.B_SilkS) and g.GetClass() == 'PCB_SHAPE':
                    self.hard[int(g.GetLayer() == pcbnew.B_SilkS)].append(self.box(g.GetBoundingBox(), 0.1))

    @staticmethod
    def box(b, m=0.0):
        return MM(b.GetLeft()) - m, MM(b.GetTop()) - m, MM(b.GetRight()) + m, MM(b.GetBottom()) + m

    def free(self, box, side, own=None):
        x0, y0, x1, y1 = box
        hit = lambda o: x0 < o[2] and o[0] < x1 and y0 < o[3] and o[1] < y1
        for x, y in ((x0, y0), (x1, y0), (x0, y1), (x1, y1)):
            px, py = abs(x - 100), abs(y - 100)
            if px > PL.W / 2 - 0.4 or py > PL.L / 2 - 0.4 or px + py > PL.W / 2 + PL.L / 2 - PL.CHAMFER - 0.6:
                return False
        r = (x0 - 100, 100 - y1, x1 - 100, 100 - y0)
        if any(PL.rect_circle(r, sx * PL.HOLE, sy * PL.HOLE, PL.RING) for sx in (-1, 1) for sy in (-1, 1)):
            return False
        return not any(hit(o) for o in self.hard[side]) and not any(hit(o) for ref, o in self.soft[side] if ref != own)

    def put(self, t, side, spots, own=None):
        """Move text t to the first free (x, y, angle); False if there is none."""
        for x, y, a in spots:
            t.SetTextAngleDegrees(a)
            t.SetPosition(pcbnew.VECTOR2I(NM(x), NM(y)))
            b = self.box(t.GetBoundingBox())
            # centre the drawn box on the spot
            t.SetPosition(pcbnew.VECTOR2I(NM(2 * x - (b[0] + b[2]) / 2), NM(2 * y - (b[1] + b[3]) / 2)))
            b = self.box(t.GetBoundingBox(), 0.05)
            if self.free(b, side, own):
                self.hard[side].append(b)
                return True
        return False


def style(t, side, h=0.8):
    t.SetTextSize(pcbnew.VECTOR2I(NM(h), NM(h)))
    t.SetTextThickness(NM(0.15))
    t.SetLayer(pcbnew.B_SilkS if side else pcbnew.F_SilkS)
    t.SetMirrored(bool(side))
    t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER)
    t.SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER)


def label(board, silk, text, side, spots, h=0.8, own=None):
    t = pcbnew.PCB_TEXT(board)
    t.SetText(text)
    style(t, side, h)
    if not silk.put(t, side, spots, own):
        return False
    board.Add(t)
    return True


def ring(x, y, rmax, step=0.25, angles=(0, 90)):
    """Spots around a point, nearest first."""
    n = int(rmax / step)
    pts = sorted((i * i + j * j, i, j) for i in range(-n, n + 1) for j in range(-n, n + 1) if i * i + j * j <= n * n)
    for _, i, j in pts:
        for a in angles:
            yield x + i * step, y + j * step, a


def around(box, w, h, reach=1.5):
    """Spots just outside a part, nearest first, for text about w x h."""
    x0, y0, x1, y1 = box
    cx, cy, out = (x0 + x1) / 2, (y0 + y1) / 2, []
    for k in range(int(reach / 0.1) + 1):
        d = k * 0.1
        for s in (0, -0.4, 0.4, -0.8, 0.8, -1.2, 1.2):
            out += [(d + abs(s) / 2, cx + s, y0 - h / 2 - 0.1 - d, 0), (d + abs(s) / 2, cx + s, y1 + h / 2 + 0.1 + d, 0),
                    (d + abs(s) / 2, x0 - h / 2 - 0.1 - d, cy + s, 90), (d + abs(s) / 2, x1 + h / 2 + 0.1 + d, cy + s, 90),
                    (d + abs(s) / 2 + .05, x0 - w / 2 - 0.1 - d, cy + s, 0), (d + abs(s) / 2 + .05, x1 + w / 2 + 0.1 + d, cy + s, 0)]
    return [o[1:] for o in sorted(out, key=lambda o: o[0])]


def labels(board):
    for d in list(board.GetDrawings()):
        if d.GetLayer() in (pcbnew.F_SilkS, pcbnew.B_SilkS):
            board.Delete(d)
    for f in board.GetFootprints():                  # drawn lines that run off the board edge (J2)
        for g in list(f.GraphicalItems()):
            if g.GetClass() == 'PCB_SHAPE' and g.GetLayer() in (pcbnew.F_SilkS, pcbnew.B_SilkS):
                b = Silk.box(g.GetBoundingBox())
                if min(b[0] - 80, 120 - b[2], b[1] - 70, 130 - b[3]) < 0.35:
                    f.Delete(g)
    silk, missing = Silk(board), []
    fps = {f.GetReference(): f for f in board.GetFootprints()}
    # the power and buzzer pads first: their polarity must be readable
    for ref in ('TP2', 'TP3', 'TP4', 'TP5'):
        side, name = int(fps[ref].IsFlipped()), NAMES[ref]
        for o in ('TP2', 'TP3'):
            silk.soft[0] = [x for x in silk.soft[0] if x[0] != o]
        if not label(board, silk, name, side, around(P.pad_box(fps[ref]), 0.7 * len(name), 0.8, 2.5), own=ref):
            missing.append(f'{ref} {name}')
    # pin names: a whole connector on its own side, else a whole connector on the other side under the
    # pads, else only "1" at pin 1
    where = defaultdict(list)
    for ref, names in PIN_NAMES.items():
        f, own_side = fps[ref], int(fps[ref].IsFlipped())
        pads = {p.GetNumber(): p for p in f.Pads() if p.GetNumber().isdigit()}

        def spots(num, name, d):
            b = silk.box(pads[num].GetBoundingBox())
            cx, cy, L = (b[0] + b[2]) / 2, (b[1] + b[3]) / 2, 0.75 * len(name)
            if ref in ('J5', 'J8'):                  # pad rows that run front to back
                s = 1 if cx < 100 else -1
                return (b[2] if s > 0 else b[0]) + s * (L / 2 + 0.2 + d), cy, 0
            s = 1 if cy < 100 else -1
            return cx, (b[3] if s > 0 else b[1]) + s * (L / 2 + 0.2 + d), 90

        tries = [(own_side, names.split(), k / 10) for k in range(0, 31)]
        tries += [(1 - own_side, names.split(), k / 10) for k in sorted(range(-40, 41), key=abs)]
        tries += [(own_side, ['1'], 0), *([(own_side, ['1'], 1)] if ref == 'J5' else [])]
        for side, texts, d in tries:                 # the same offset for every pin: one straight row
            mark, new = len(silk.hard[side]), []
            for num, name in enumerate(texts, 1):
                t = pcbnew.PCB_TEXT(board)
                t.SetText(name)
                style(t, side)
                sp = [spots(str(num), name, d)]
                if len(texts) == 1:
                    q = pads['1'].GetPosition()
                    sp = list(ring(MM(q.x), MM(q.y), 2.3, angles=(0,)))      # near enough not to look like the next connector's
                if not silk.put(t, side, sp, ref if len(texts) > 1 or d else None):   # a lone 1 clear of the body if it can be
                    break
                new.append(t)
            if len(new) == len(texts):
                for t in new:
                    board.Add(t)
                where['pin 1 only' if len(texts) == 1 else 'own side' if side == own_side else 'other side'].append(ref)
                break
            del silk.hard[side][mark:]
        else:
            missing.append(f'{ref} pin 1 (corner tick only)')
    print('pin names:', dict(where))
    for ref, name in NAMES.items():
        if ref in ('TP2', 'TP3', 'TP4', 'TP5'):
            continue
        f, side = fps[ref], int(fps[ref].IsFlipped())
        box = P.crtyd_box(f)
        if not label(board, silk, name, side, around(box, 0.8 * len(name), 1.0, 3.0), h=0.8 if ref[0] == 'T' else 1.0):
            if not label(board, silk, name, side, around(box, 0.7 * len(name), 0.8, 6.0), own=ref):
                missing.append(f'{ref} {name}')
    if not label(board, silk, 'FRONT ^', 0, ring(100, 74, 14, angles=(0,)), h=1.0):
        missing.append('front arrow')
    for side in (0, 1):
        if not label(board, silk, REV, side, ring(100, 112, 18), h=1.0):
            missing.append(f'{REV} side {side}')
    shown, hidden = 0, []
    for ref, f in sorted(fps.items(), key=lambda k: (k[0][0] not in 'UYQL', k[0])):
        t, side = f.Reference(), int(f.IsFlipped())
        style(t, side)
        ok = ref not in NAMES and ref[0] != 'H' and ref != 'J3' and silk.put(t, side, around(P.crtyd_box(f), 0.7 * len(ref), 0.8))
        t.SetVisible(bool(ok))
        shown += bool(ok)
        if not ok and ref not in NAMES and ref[0] != 'H':
            hidden.append(ref)
    print(f'labels that do not fit: {missing or "none"}')
    print(f'part references shown: {shown}; hidden for lack of room: {len(hidden)}')


# ------------------------------------------------------------------ files
def cli(*a):
    r = subprocess.run([CLI, *map(str, a)], capture_output=True, text=True)
    if r.returncode:
        sys.exit(f'kicad-cli {a[:3]}: {r.stdout}{r.stderr}')


def check():
    out = WORK / 'fab_drc.json'
    cli('pcb', 'drc', '--severity-all', '--schematic-parity', '--format', 'json', '-o', out, PCB)
    d = json.loads(out.read_text(encoding='utf-8'))
    print('DRC:', dict(Counter((v['severity'], v['type']) for v in d['violations'])), '; unconnected', len(d['unconnected_items']),
          '; schematic parity', len(d['schematic_parity']))
    for x in d['schematic_parity'][:5]:
        print('  ', x['description'], x['items'][0]['description'])
    if d['unconnected_items'] or any(v['severity'] == 'error' for v in d['violations']):
        sys.exit('board is not clean: no files written')


def files(board):
    if FAB.exists():
        shutil.rmtree(FAB)
    g = FAB / 'gerber'
    g.mkdir(parents=True)
    layers = 'F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts'
    cli('pcb', 'export', 'gerbers', '--layers', layers, '--subtract-soldermask', '-o', str(g) + '/', PCB)
    cli('pcb', 'export', 'drill', '--format', 'excellon', '--excellon-units', 'mm', '--excellon-separate-th',
        '--excellon-oval-format', 'alternate', '-o', str(g) + '/', PCB)
    with zipfile.ZipFile(FAB / 'fc_rev_a_gerbers.zip', 'w', zipfile.ZIP_DEFLATED) as z:
        for f in sorted(g.iterdir()):
            if f.suffix != '.gbrjob':
                z.write(f, f.name)
    bom, cpl, bad = defaultdict(list), [], []
    key = lambda r: (re.match(r'\D+', r)[0], int(re.search(r'\d+', r)[0]))
    for f in sorted(board.GetFootprints(), key=lambda f: key(f.GetReference())):
        if f.IsDNP() or f.IsExcludedFromBOM():
            continue
        ref, name = f.GetReference(), f.GetFPID().GetUniStringLibItemName()
        lcsc = next((x.GetText() for x in f.GetFields() if x.GetName() == 'LCSC'), '')
        if not lcsc:
            bad.append(ref)
        bom[f.GetValue(), name, lcsc].append(ref)
        side, rot = int(f.IsFlipped()), f.GetOrientationDegrees()
        rot = ((180 - rot) if side else rot) + ROTATION.get(lcsc, 0)
        x0, y0, x1, y1 = P.pad_box(f)                # JLC places by the middle of the pads
        c = ((x0 + x1) / 2, (y0 + y1) / 2) if ref[0] == 'J' else (MM(f.GetPosition().x), MM(f.GetPosition().y))
        cpl.append([ref, f'{c[0]:.3f}mm', f'{-c[1]:.3f}mm', 'Bottom' if side else 'Top', f'{rot % 360:.0f}'])
    with open(FAB / 'fc_rev_a_bom.csv', 'w', newline='', encoding='utf-8') as o:
        w = csv.writer(o)
        w.writerow(['Comment', 'Designator', 'Footprint', 'LCSC Part #'])
        w.writerows([v, ','.join(r), n, l] for (v, n, l), r in bom.items())
    with open(FAB / 'fc_rev_a_cpl.csv', 'w', newline='', encoding='utf-8') as o:
        w = csv.writer(o)
        w.writerow(['Designator', 'Mid X', 'Mid Y', 'Layer', 'Rotation'])
        w.writerows(cpl)
    for s, n in (('F', 'top'), ('B', 'bottom')):
        cli('pcb', 'export', 'pdf', '--mode-single', '--black-and-white', *(['--mirror'] if s == 'B' else []),
            '-l', f'{s}.Fab,{s}.Mask,Edge.Cuts', '-o', FAB / f'assembly_{n}.pdf', PCB)
    print(f'{len(cpl)} parts placed, {len(bom)} BOM lines, without a part number: {bad or "none"}')


def main():
    board = pcbnew.LoadBoard(str(PCB))
    sync(board)
    labels(board)
    board.Save(str(PCB))
    import rules
    rules.main()
    check()
    files(board)


if __name__ == '__main__':
    main()
