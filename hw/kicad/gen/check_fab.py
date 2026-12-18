"""Compare the exported files in fab/ with the board and the schematic netlist (KiCad Python)."""
import csv
import re
import sys
import zipfile
from collections import Counter
from pathlib import Path

import pcbnew

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sexpr import find, first, parse           # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
MM = pcbnew.ToMM
b = pcbnew.LoadBoard(str(ROOT / 'fc_rev_a' / 'fc_rev_a.kicad_pcb'))
bad = 0


def say(ok, text):
    global bad
    bad += not ok
    print('ok  ' if ok else 'FAIL', text)


z = zipfile.ZipFile(ROOT / 'fab' / 'fc_rev_a_gerbers.zip')
txt = {n: z.read(n).decode().replace('\r\n', '\n') for n in z.namelist()}
want = 'F_Cu In1_Cu In2_Cu B_Cu F_Mask B_Mask F_Paste B_Paste F_Silkscreen B_Silkscreen Edge_Cuts PTH NPTH'.split()
say(len(txt) == 13 and all(any(f'-{w}.' in n for n in txt) for w in want), f'zip holds {len(txt)} files, all expected layers')


def pts(t):
    s = 10 ** -int(re.search(r'%FSLAX\d(\d)', t)[1])
    return [(int(x) * s, int(y) * s, d) for x, y, d in re.findall(r'^X(-?\d+)Y(-?\d+)(?:I-?\d+J-?\d+)?D0([123])\*', t, re.M)]


for n, t in txt.items():
    if n.endswith('.drl'):
        continue
    p = pts(t)
    xs, ys = [q[0] for q in p], [q[1] for q in p]
    box = min(xs), max(xs), min(ys), max(ys)
    fl = sum(q[2] == '3' for q in p)
    say(box[0] >= 79.99 and box[1] <= 120.01 and box[2] >= -130.01 and box[3] <= -69.99 and t.rstrip().endswith('M02*'),
        f'{n}: {fl} pads/flashes, x {box[0]:.2f}..{box[1]:.2f}, y {box[2]:.2f}..{box[3]:.2f}')
    for lay, key in ((pcbnew.F_Paste, 'F_Paste'), (pcbnew.B_Paste, 'B_Paste')):
        if key in n:
            exp = sum(q.IsOnLayer(lay) for f in b.GetFootprints() for q in f.Pads())
            say(fl == exp, f'    paste openings {fl}, board {exp}')

vias = [t for t in b.GetTracks() if t.GetClass() == 'PCB_VIA']
exp = {'PTH': Counter(), 'NPTH': Counter()}
for v in vias:
    exp['PTH'][round(MM(v.GetPosition().x), 2), round(-MM(v.GetPosition().y), 2)] += 1
for f in b.GetFootprints():
    for q in f.Pads():
        if q.GetDrillSize().x:
            k = 'NPTH' if q.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH else 'PTH'
            exp[k][round(MM(q.GetPosition().x), 2), round(-MM(q.GetPosition().y), 2)] += 1
for k in exp:
    t = next(t for n, t in txt.items() if f'-{k}.' in n)
    t = re.sub(r'^G00X(\S+?)Y(\S+)\nM15\nG01X(\S+?)Y(\S+)\n', lambda m: f'X{(float(m[1]) + float(m[3])) / 2}Y{(float(m[2]) + float(m[4])) / 2}\n', t, flags=re.M)
    t = re.sub(r'^X(\S+?)Y(\S+?)G85X(\S+?)Y(\S+)$', lambda m: f'X{(float(m[1]) + float(m[3])) / 2}Y{(float(m[2]) + float(m[4])) / 2}', t, flags=re.M)
    got = [(float(x), float(y)) for x, y in re.findall(r'^X(-?[\d.]+)Y(-?[\d.]+)$', t, re.M)]
    e = list(exp[k].elements())
    miss = [h for h in e if not any(abs(h[0] - g[0]) < .02 and abs(h[1] - g[1]) < .02 for g in got)]
    say(len(got) == len(e) and not miss, f'{k} holes {len(got)}, board {len(e)}, unmatched {len(miss)}')

net = parse((ROOT / 'fc_rev_a.net').read_text(encoding='utf-8'))
fit = set()
for c in find(first(net, 'components'), 'comp'):
    props = {str(first(x, 'name')[1]) for x in find(c, 'property')}
    if not props & {'dnp', 'exclude_from_bom'}:
        fit.add(str(first(c, 'ref')[1]))
bom = [r for x in csv.DictReader(open(ROOT / 'fab' / 'fc_rev_a_bom.csv', encoding='utf-8')) for r in x['Designator'].split(',')]
cpl = list(csv.DictReader(open(ROOT / 'fab' / 'fc_rev_a_cpl.csv', encoding='utf-8')))
refs = [x['Designator'] for x in cpl]
say(sorted(bom) == sorted(refs) == sorted(fit), f'BOM {len(bom)}, CPL {len(refs)}, schematic parts to fit {len(fit)}')
say(all(80 < float(x['Mid X'][:-2]) < 120 and -130 < float(x['Mid Y'][:-2]) < -70 for x in cpl), 'all placements on the board')
print('not fitted:', ', '.join(sorted(f.GetReference() for f in b.GetFootprints() if f.IsDNP())))
for r in 'U1 U3 U4 U5 U6 U7 U2 Q1 J2 J4 J5 J6 D3 D4 Y1 SW1'.split():
    x = next(x for x in cpl if x['Designator'] == r)
    print('  ', r, x['Layer'], x['Rotation'], end=';')
print('\nFAILED' if bad else '\nall checks passed')
sys.exit(bool(bad))
