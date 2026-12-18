"""Finish the last connections on the routed board (KiCad Python):  python ripup.py [seconds] [seed] [--imu-fan] [NET ...]

Writes the board's copper to a text file, runs the rip-up router (ripup.cpp, built with MSVC into
route/), applies its result, refills the zones, saves and runs DRC. Every track that is not in the way
of a missing connection stays as it was. Nets named on the command line are stripped and rerouted.
Locked tracks and vias (the power copper laid by power.py) are never moved.
It first sets the IMU keep-outs to the size in pcb.py and gives starved pads a solid pour connection.
"""
import json
import os
import subprocess
import sys
from collections import Counter
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
PCB = HERE.parent / 'fc_rev_a' / 'fc_rev_a.kicad_pcb'
WORK = HERE.parent / 'route'
KICAD_CLI = r'C:/Program Files/KiCad/10.0/bin/kicad-cli.exe'
LAYERS = [pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu]
MM, NM = pcbnew.ToMM, pcbnew.FromMM
sys.path.insert(0, str(HERE))
import pcb as P        # noqa: E402
import route as R      # noqa: E402


def drc():
    out = WORK / 'ripup_drc.json'
    subprocess.run([KICAD_CLI, 'pcb', 'drc', '--format', 'json', '-o', str(out), str(PCB)], capture_output=True, check=True)
    return json.loads(out.read_text(encoding='utf-8'))


def report(d):
    print('DRC errors:', dict(Counter(v['type'] for v in d['violations'] if v['severity'] == 'error')) or 'none',
          '; unconnected:', len(d['unconnected_items']))
    for u in d['unconnected_items']:
        print('  ', ' ; '.join('%s @(%.2f,%.2f)' % (i['description'], i['pos']['x'], i['pos']['y']) for i in u['items']))


def solid_pads(board, d):
    for v in d['violations']:
        if v['type'] == 'starved_thermal':
            for it in v['items']:
                s = it['description']
                if 'ad ' in s and ' of ' in s:
                    num, ref = s.split('ad ')[1].split(' ')[0], s.split(' of ')[1].split(' ')[0]
                    for p in board.FindFootprintByReference(ref).Pads():
                        if p.GetNumber() == num:
                            p.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_FULL)


# IMU pads 2..7 side: one short track and one via per pad (6 and 7 share), vias just outside the
# no-via zone, so no pad is fenced in by its neighbour. Points in KiCad mm; the last one gets the via.
IMU_FAN = [('2', [(98.74, 101.0), (97.72, 101.0), (97.47, 101.25)]),
           ('3', [(98.74, 100.5), (97.47, 100.5)]),
           ('4', [(98.74, 100.0), (97.72, 100.0), (97.47, 99.75)]),
           ('5', [(98.74, 99.5), (98.45, 99.5), (98.2, 99.2), (96.7, 99.2)]),
           ('6', [(98.74, 99.0), (98.74, 98.5)]),
           ('7', [(98.74, 98.5), (97.57, 98.5), (97.47, 98.6)])]


def imu_fan(board):
    u6, new = board.FindFootprintByReference('U6'), []
    nets = {u6.FindPadByNumber(n).GetNetCode() for n, _ in IMU_FAN}
    for num, path in IMU_FAN:
        net, v = u6.FindPadByNumber(num).GetNetCode(), [pcbnew.VECTOR2I(NM(x), NM(y)) for x, y in path]
        for a, b in zip(v, v[1:]):
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(a)
            t.SetEnd(b)
            t.SetLayer(pcbnew.F_Cu)
            t.SetWidth(NM(0.15))
            t.SetNetCode(net)
            new.append(t)
        if num != '6':
            t = pcbnew.PCB_VIA(board)
            t.SetPosition(v[-1])
            t.SetWidth(NM(0.6))
            t.SetDrill(NM(0.3))
            t.SetNetCode(net)
            new.append(t)
    gone = 0
    for o in list(board.GetTracks()):
        c = o.GetBoundingBox().GetCenter()
        old = (o.GetNetCode() in nets and o.IsOnLayer(pcbnew.F_Cu) and 97.0 < MM(c.x) < 99.1 and 98.3 < MM(c.y) < 101.4)
        hit = any(o.GetNetCode() != t.GetNetCode() and o.IsOnLayer(l) and t.IsOnLayer(l)
                  and o.GetEffectiveShape(l).Collide(t.GetEffectiveShape(l), NM(0.15)) for t in new for l in LAYERS)
        if old or hit:
            board.Delete(o)
            gone += 1
    for t in new:
        board.Add(t)
    print('IMU fan-out placed,', gone, 'old tracks and vias removed')


def pts(chain):
    return ' '.join([str(chain.PointCount())] + [f'{MM(chain.CPoint(i).x):.6f} {MM(chain.CPoint(i).y):.6f}'
                                                  for i in range(chain.PointCount())])


def in_solder_pad(p):
    """Surface pads that get paste, plus the SWD pogo pads; not the test and wire pads."""
    return p.GetDrillSize().x == 0 and not p.GetParentFootprint().GetReference().startswith('TP')


def vias_in_pads(board):
    pads = [p for f in board.GetFootprints() for p in f.Pads() if in_solder_pad(p)]
    out = []
    for t in board.GetTracks():
        if t.GetClass() == 'PCB_VIA':
            c = t.GetPosition()
            for p in pads:
                l = pcbnew.F_Cu if p.IsOnLayer(pcbnew.F_Cu) else pcbnew.B_Cu
                if p.GetEffectiveShape(l).Collide(pcbnew.SEG(c, c), t.GetDrillValue() // 2 + NM(0.09)):
                    out.append((t, f'{p.GetParentFootprint().GetReference()}.{p.GetNumber()}'))
                    break
    return out


WIDTH = {'Power': 0.5, 'HV': 0.25, 'USB': 0.2, 'Plane': 0.2}


def export(board, path):
    prot = set(R.STAGES['A']['nets'])
    out, clr = [], {}
    tracks = list(board.GetTracks())
    pads = [p for f in board.GetFootprints() for p in f.Pads()]
    for it in tracks + pads:
        clr.setdefault(it.GetNetCode(), MM(it.GetOwnClearance(pcbnew.F_Cu)))
    for name, n in board.GetNetsByName().items():
        name, c = str(name), n.GetNetCode()
        if c not in clr:
            continue
        plane = name in ('GND', '3V3')
        s = R.short(name) or 'none'
        out.append(f"N {c} {s.replace(' ', '_')} {clr[c]} {WIDTH.get(n.GetNetClassName().split(',')[0], 0.15)} {int(s in prot)} {int(name == 'GND')} {int(plane)}")
    if 0 in clr and not any(x.startswith('N 0 ') for x in out):
        out.append('N 0 none 0.15 0.15 1 0 0')
    for p in pads:
        mask = sum(1 << i for i, l in enumerate(LAYERS) if p.IsOnLayer(l))
        ps = pcbnew.SHAPE_POLY_SET()
        p.TransformShapeToPolygon(ps, pcbnew.B_Cu if mask == 4 else pcbnew.F_Cu, 0, NM(0.002), pcbnew.ERROR_OUTSIDE)
        c, hole = p.GetPosition(), (0, 0, 0, 0, 0)
        if p.GetDrillSize().x > 0:
            h = p.GetEffectiveHoleShape()
            s = h.GetSeg()
            hole = (MM(s.A.x), MM(s.A.y), MM(s.B.x), MM(s.B.y), MM(h.GetWidth()) / 2)
        if ps.OutlineCount() == 0:
            continue
        out.append(f"P {p.GetNetCode()} {mask} {int(in_solder_pad(p))} {MM(c.x)} {MM(c.y)} {' '.join(map(str, hole))} {pts(ps.Outline(0))}")
    for i, t in enumerate(tracks):
        a, b = t.GetStart(), t.GetEnd()
        via = t.GetClass() == 'PCB_VIA'
        w = MM(t.GetWidth(pcbnew.F_Cu)) if via else MM(t.GetWidth())
        out.append(f'T {i} {t.GetNetCode()} {-1 if via else LAYERS.index(t.GetLayer())} {MM(a.x)} {MM(a.y)} {MM(b.x)} {MM(b.y)} '
                   f'{w} {MM(t.GetDrillValue()) if via else 0} {int(t.IsLocked())}')
    for z in board.Zones():
        if z.GetIsRuleArea():
            mask = sum(1 << i for i, l in enumerate(LAYERS) if z.IsOnLayer(l)) if z.GetDoNotAllowTracks() else 0
            out.append(f'A {mask} {int(z.GetDoNotAllowVias())} {pts(z.Outline().Outline(0))}')
        else:
            for i, l in enumerate(LAYERS):
                if z.IsOnLayer(l):
                    ps = z.GetFilledPolysList(l)
                    for k in range(ps.OutlineCount()):
                        out.append(f'Z {z.GetNetCode()} {i} {pts(ps.Outline(k))}')
    for c in P.holes():
        out.append(f"R {MM(c.x)} {MM(c.y)} {P.PL.RING} {board.FindNet('/Power/CHASSIS').GetNetCode()}")
    o = pcbnew.SHAPE_POLY_SET()
    board.GetBoardPolygonOutlines(o, False)
    out.append(f'E {pts(o.Outline(0))}')
    path.write_text('\n'.join(out) + '\n', encoding='ascii')
    return tracks


def apply(board, tracks, path):
    kept, new = set(), []
    for ln in path.read_text().splitlines():
        v = ln.split()
        if int(v[0]) < 1000000:
            kept.add(int(v[0]))
        else:
            new.append((int(v[1]), int(v[2]), *map(float, v[3:])))
    for i, t in enumerate(tracks):
        if i not in kept:
            board.Delete(t)
    for net, layer, x1, y1, x2, y2, w, drill in new:
        a, b = pcbnew.VECTOR2I(NM(x1), NM(y1)), pcbnew.VECTOR2I(NM(x2), NM(y2))
        if layer < 0:
            t = pcbnew.PCB_VIA(board)
            t.SetPosition(a)
            t.SetDrill(NM(drill))
        else:
            t = pcbnew.PCB_TRACK(board)
            t.SetStart(a)
            t.SetEnd(b)
            t.SetLayer(LAYERS[layer])
        t.SetWidth(NM(w))
        t.SetNetCode(net)
        board.Add(t)
    print(f'tracks and vias: {len(tracks) - len(kept)} removed, {len(new)} added, {len(kept)} untouched')


def main():
    secs = sys.argv[1] if len(sys.argv) > 1 else '300'
    seed = sys.argv[2] if len(sys.argv) > 2 else '1'
    strip = set(sys.argv[3:]) - {'--imu-fan'}
    board = pcbnew.LoadBoard(str(PCB))
    if not (WORK / 'ripup.exe').exists():
        subprocess.run(['cmd', '/c', str(HERE / 'build_ripup.bat')], check=True)
    solid_pads(board, drc())
    for z in board.Zones():
        if z.GetZoneName() in ('IMU_KO_vias', 'IMU_KO_bottom'):
            o = z.Outline()
            o.RemoveAllContours()
            o.NewOutline()
            for x, y in P._rect(-2.2, -2.5, 2.2, 2.5):
                o.Append(P.V(x, y))
    for t in list(board.GetTracks()):
        thin_usb = 'USB_D' in t.GetNetname() and t.GetClass() == 'PCB_TRACK' and t.GetWidth() < NM(0.19)
        if (R.short(t.GetNetname()) in strip or thin_usb) and not t.IsLocked():
            board.Delete(t)
    P.grommet_rings(board)
    n = 0
    for t in list(board.GetTracks()):              # old tracks inside the rings
        if t.GetNetname() != '/Power/CHASSIS' and any(
                t.IsOnLayer(l) and t.GetEffectiveShape(l).Collide(pcbnew.SEG(c, c), NM(P.PL.RING)) for c in P.holes() for l in (pcbnew.F_Cu, pcbnew.B_Cu)):
            board.Delete(t)
            n += 1
    print('tracks and vias cleared from the grommet rings:', n)
    vip = vias_in_pads(board)
    print('vias in solder pads removed:', len(vip), dict(Counter(R.short(t.GetNetname()) for t, _ in vip)))
    for t, _ in vip:
        board.Delete(t)
    if '--imu-fan' in sys.argv:
        imu_fan(board)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    tracks = export(board, WORK / 'ripup_in.txt')
    jobs = []
    for k in range(int(seed), int(seed) + max(1, (os.cpu_count() or 4) // 2)):      # one random start per two cores
        out = WORK / f'ripup_out_{k}.txt'
        out.unlink(missing_ok=True)
        jobs.append((k, out, subprocess.Popen([str(WORK / 'ripup.exe'), str(WORK / 'ripup_in.txt'), str(out), secs, str(k)],
                                              stdout=subprocess.PIPE, text=True)))
    res = []
    for k, out, p in jobs:
        text = p.communicate()[0]
        _, n, length = next(x for x in text.splitlines() if x.startswith('RESULT')).split()
        res.append((int(n), float(length), k, out, text))
    res.sort()
    print('open per start:', [r[0] for r in res])
    print(res[0][4])
    apply(board, tracks, res[0][3])
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.Save(str(PCB))
    report(drc())
    print('vias in solder pads:', [n for _, n in vias_in_pads(pcbnew.LoadBoard(str(PCB)))] or 'none')


if __name__ == '__main__':
    main()
