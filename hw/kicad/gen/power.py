"""Bring the routed board up to the netlist and lay the power corner by hand (KiCad Python):  python power.py

The routed board is the master, so this edits it in place:
- footprints that changed or are new come from the netlist, dropped ones go, everything else stays put
- the input protection and the 3V3 converter get fixed positions and fixed, wide, locked copper, so the
  converter's input current loop is one short piece of copper (TLV62569 and TPS25947 layout guides)
- the other new parts go next to the pin they serve (the search in passives.py)
- each ESD array and switch gets its own ground via beside the ground pin
- signal tracks in the way are removed; ripup.py reroutes them and never moves the locked copper
"""
import math
import sys
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import passives as PA  # noqa: E402
import pcb as P        # noqa: E402

PCB = P.PRJ / 'fc_rev_a.kicad_pcb'
MM, NM = pcbnew.ToMM, pcbnew.FromMM
B, F, I2 = pcbnew.B_Cu, pcbnew.F_Cu, pcbnew.In2_Cu

# ref: x, y (KiCad mm), rotation; all on the bottom
FIXED = {'U4': (106.0, 125.75, 0), 'C34': (108.65, 125.75, -90), 'C19': (110.2, 125.75, -90),
         'L1': (101.7, 124.8, 180), 'C20': (101.7, 127.3, 0), 'R9': (105.6, 128.35, 0), 'R10': (107.6, 128.35, 0),
         'D3': (115.3, 120.86, 0), 'R45': (110.6, 122.35, 180), 'R46': (110.6, 123.37, 180),
         'U2': (112.85, 125.4, -90), 'C16': (114.85, 125.65, -90), 'C15': (116.5, 125.6, -90),
         'R4': (112.3, 127.95, -90), 'C35': (113.7, 127.95, -90), 'C17': (95.9, 128.25, 180), 'U12': (95.5, 124.7, 180),
         'C36': (98.45, 124.6, -90)}
# placed by search, in this order: ref -> (anchor, side) as in passives.py
SEARCH = {'U13': (('pos', 3.0, 23.5), 'bot'), 'U14': (('pos', -5.0, 22.0), 'bot'),
          'R47': (('pad', 'U12'), 'bot'), 'C37': (('net', 'U12', '5V_EXT1'), 'bot'),
          'C38': (('pad', 'U13'), 'bot'), 'R48': (('pad', 'U13'), 'bot'), 'C39': (('net', 'U13', '5V_EXT2'), 'bot'),
          'C40': (('pad', 'U14'), 'bot'), 'R49': (('pad', 'U14'), 'bot'), 'C41': (('net', 'U14', '3V3_SYNC'), 'bot'),
          'D7': (('net', 'C32', 'CURR_SENSE'), 'bot'), 'C22': (('pad', 'U5'), 'top'),
          'R39': (('pad', 'J6'), 'bot'), 'R40': (('pad', 'J6'), 'bot'), 'C18': (('pad', 'D4'), 'bot'),
          'R43': (('pad', 'J11'), 'bot'), 'R44': (('pad', 'R43'), 'bot'), 'C33': (('pad', 'R43'), 'bot')}

IN5, MAIN, SW, V3, GND = '/Power/5V_IN', '5V_MAIN', '/Power/BUCK_SW', '3V3', 'GND'
# net, layer, width, points
TRACKS = [
    # 5 V input: wire pad vias -> TVS -> capacitors -> eFuse
    (IN5, B, 1.5, [(113.0, 120.86), (113.0, 122.75)]),
    (IN5, B, 1.2, [(112.7, 123.0), (115.0, 123.0)]),
    (IN5, B, 1.0, [(115.0, 123.1), (116.5, 124.6)]),
    (IN5, B, 0.8, [(114.85, 123.1), (114.85, 125.1)]),
    (IN5, B, 0.3, [(112.85, 125.15), (114.85, 125.15)]),
    (IN5, B, 0.3, [(111.11, 122.35), (112.4, 122.6)]),
    ('/Power/EFUSE_EN', B, 0.15, [(112.15, 124.4), (111.8, 124.05), (111.11, 123.37)]),
    ('/Power/EFUSE_EN', B, 0.15, [(111.11, 123.37), (110.09, 122.35)]),
    ('/Power/EFUSE_ILM', B, 0.15, [(112.625, 126.3), (112.625, 127.0), (112.3, 127.44)]),
    ('/Power/EFUSE_DVDT', B, 0.15, [(113.55, 126.4), (113.7, 127.4)]),
    (GND, B, 0.25, [(113.075, 126.3), (113.05, 128.9)]),
    (GND, B, 0.3, [(112.3, 128.46), (113.7, 128.43)]),
    # eFuse output -> converter input
    (MAIN, B, 0.3, [(112.85, 125.65), (111.0, 125.65)]),
    (MAIN, B, 0.8, [(111.0, 125.65), (110.3, 124.9)]),
    (MAIN, B, 0.7, [(110.3, 124.85), (107.4, 124.85)]),
    (MAIN, B, 0.8, [(107.3, 124.7), (107.3, 123.5), (108.7, 123.5), (108.7, 124.85)]),
    # converter: input ground loop, switch node, output
    (GND, B, 0.7, [(104.87, 125.75), (107.4, 125.75)]),
    (GND, B, 0.5, [(107.4, 125.75), (108.65, 126.3)]),
    (GND, B, 0.8, [(108.75, 126.45), (110.2, 126.7), (110.2, 127.75)]),
    (GND, B, 0.6, [(109.5, 127.8), (111.1, 127.8)]),
    (GND, B, 0.3, [(108.11, 128.35), (109.5, 127.8)]),
    (GND, B, 0.4, [(104.87, 125.75), (103.9, 125.85), (103.75, 126.6), (102.65, 127.3)]),
    (SW, B, 0.7, [(104.87, 124.8), (102.8, 124.8)]),
    (V3, B, 1.0, [(100.63, 124.8), (100.7, 127.3)]),
    (V3, B, 0.6, [(100.63, 124.05), (101.55, 124.05), (101.55, 125.3), (100.63, 125.3)]),
    (V3, B, 0.6, [(101.55, 125.3), (101.55, 125.95)]),
    (GND, B, 0.6, [(102.65, 127.3), (102.65, 128.75)]),
    (GND, B, 0.6, [(102.0, 128.85), (103.4, 128.85)]),
    # converter enable to its input; input trunk to the GPS/receiver switch and the rest of the board
    (MAIN, B, 0.25, [(104.87, 126.7), (105.7, 127.35)]),
    (MAIN, I2, 0.25, [(105.7, 127.35), (105.4, 127.0), (105.4, 124.4), (107.3, 123.45)]),
    (MAIN, F, 0.8, [(108.7, 123.1), (97.4, 123.1)]),
    (MAIN, B, 0.6, [(98.1, 123.2), (96.7, 123.3)]),
    (MAIN, B, 0.5, [(98.1, 123.2), (98.45, 124.1)]),
    (MAIN, B, 0.35, [(97.6, 123.2), (97.7, 123.5), (97.7, 125.65), (96.64, 125.65)]),
    (MAIN, B, 0.5, [(96.95, 125.65), (97.35, 127.9)]),
    (GND, B, 0.3, [(96.64, 124.7), (95.5, 124.7)]),
    # converter feedback
    ('/Power/BUCK_FB', B, 0.2, [(106.11, 128.35), (107.09, 128.35)]),
    ('/Power/BUCK_FB', B, 0.2, [(107.09, 128.35), (107.13, 126.7)]),
    # input capacitor and TVS grounds
    (GND, B, 0.6, [(114.85, 126.2), (116.5, 126.6)]),
    (GND, B, 0.6, [(116.5, 126.6), (116.15, 127.7)]),
    (GND, B, 0.6, [(115.5, 127.6), (116.8, 127.8)]),
    (GND, B, 1.2, [(117.6, 120.86), (117.65, 122.35)]),
    (GND, B, 0.6, [(117.0, 122.45), (118.3, 122.45)]),
]
VIAS = [(IN5, [(112.05, 122.45), (112.65, 122.45), (113.25, 122.45), (113.85, 122.45)]),
        (MAIN, [(107.3, 123.45), (108.0, 123.45), (108.7, 123.45), (97.4, 123.2), (98.1, 123.2)]),
        (V3, [(101.55, 124.05), (101.55, 124.65), (101.55, 125.3), (101.55, 125.95)]),
        (GND, [(109.5, 127.8), (110.3, 127.8), (111.1, 127.8),
               (102.0, 128.85), (102.7, 128.85), (103.4, 128.85), (113.05, 129.0), (115.5, 127.6), (116.15, 127.7),
               (116.8, 127.8), (117.0, 122.45), (117.65, 122.45), (118.3, 122.45)])]
SMALL_VIAS = [(GND, [(103.9, 125.85), (106.0, 126.42), (95.5, 124.7)]), (MAIN, [(105.7, 127.35)])]        # 0.5 mm, where a 0.6 mm one does not fit
GND_VIA = [('U3', '2'), ('U8', '2'), ('U9', '2'), ('U10', '2'), ('U11', '2'), ('D6', '2'), ('D7', '1'), ('U13', '2'), ('U14', '2')]
# tracks of nets whose parts moved or whose pins changed: rerouted from scratch
POWER = {IN5, MAIN, SW, '5V_EXT1', '5V_EXT2', '3V3_SYNC', '/Power/VBUS', '/Connectors/VJET12'}     # 0.2 mm clearance class
REROUTE = {'5V_IN', '5V_MAIN', '5V_EXT1', '5V_EXT2', '3V3_SYNC', 'BUCK_SW', 'BUCK_FB', 'LM_CE', 'VJET12_SENSE', 'CURR_SENSE',
           'EFUSE_EN', 'EFUSE_ILM', 'EFUSE_DVDT'}


def v2(x, y):
    return pcbnew.VECTOR2I(NM(x), NM(y))


def sync(board, comps):
    """Footprints, values and nets as in the netlist. Returns the refs that still need a place."""
    nets = {str(n): i for n, i in board.GetNetsByName().items()}
    for c in comps.values():
        for n in c['pads'].values():
            if n not in nets:
                nets[n] = pcbnew.NETINFO_ITEM(board, n)
                board.Add(nets[n])
    have, new = {f.GetReference(): f for f in board.GetFootprints()}, []
    for ref in sorted(set(have) - set(comps)):
        print('removed', ref, have[ref].GetValue())
        board.Delete(have.pop(ref))
    for ref, c in sorted(comps.items()):
        lib, name = c['footprint'].split(':')
        fp, old = have.get(ref), None
        if fp is None or fp.GetFPIDAsString() != c['footprint']:
            path = P.PRJ / 'fc_rev_a.pretty' if lib == 'fc_rev_a' else P.STD / f'{lib}.pretty'
            old, fp = fp, pcbnew.FootprintLoad(str(path), name)
            fp.SetFPID(pcbnew.LIB_ID(lib, name))
            fp.SetReference(ref)
            fp.SetPath(pcbnew.KIID_PATH(c['sheet_ts'] + c['ts']))
            board.Add(fp)
            if old:
                if old.IsFlipped():
                    P.flip(fp)
                fp.SetOrientation(old.GetOrientation())
                fp.SetPosition(old.GetPosition())
                board.Delete(old)
            new.append(ref)
            print('replaced' if old else 'added', ref, c['value'], c['footprint'])
        fp.SetValue(c['value'])
        for p in fp.Pads():
            n = c['pads'].get(p.GetNumber()) if p.GetNumber() else None
            if n:
                p.SetNet(nets[n])
            elif p.GetNetCode():
                p.SetNetCode(0)
    return new


def search_place(board, fps, comps):
    occ = PA.Board(P.V, P.crtyd_box)
    for ref, fp in fps.items():
        if ref not in SEARCH:
            occ.add(fp, 'bot' if fp.IsFlipped() else 'top')
    occ.occ['bot'].append(('Y1-under', P.crtyd_box(fps['Y1'])))
    for t in board.GetTracks():                       # and off the fixed copper
        if t.IsLocked():
            b = t.GetBoundingBox()
            occ.occ['bot'].append(('fixed', (MM(b.GetLeft()), MM(b.GetTop()), MM(b.GetRight()), MM(b.GetBottom()))))
    used = set()
    for ref, (spec, side) in SEARCH.items():
        fp = fps[ref]
        if (side == 'bot') != fp.IsFlipped():
            P.flip(fp)
        if spec[0] == 'net':
            pad = next(p for p in fps[spec[1]].Pads() if p.GetNetname() == spec[2])
            ax, ay, anet = MM(pad.GetPosition().x) - 100, 100 - MM(pad.GetPosition().y), spec[2]
        else:
            ax, ay, anet = PA.anchor_point(spec, fp, fps, comps, used)
        best, first_r, r = None, None, 0.0
        while r < 16 and (first_r is None or r <= first_r + 0.8):
            n = max(1, int(2 * math.pi * r / 0.25))
            for deg in (0, 90, 180, 270):
                fp.SetOrientationDegrees(deg)
                fp.SetPosition(P.V(0, 0))
                b = P.crtyd_box(fp)
                cx, cy, hw, hh = (b[0] + b[2]) / 2 - 100, 100 - (b[1] + b[3]) / 2, (b[2] - b[0]) / 2, (b[3] - b[1]) / 2
                pads = [(MM(q.GetPosition().x) - 100 - cx, 100 - MM(q.GetPosition().y) - cy) for q in fp.Pads()
                        if anet and q.GetNetname() == anet]
                for k in range(n):
                    x, y = ax + r * math.cos(2 * math.pi * k / n), ay + r * math.sin(2 * math.pi * k / n)
                    if not occ.ok((100 + x - hw, 100 - y - hh, 100 + x + hw, 100 - y + hh), side):
                        continue
                    d = min(math.hypot(x + px - ax, y + py - ay) for px, py in pads) if pads else r
                    first_r = r if first_r is None else first_r
                    if best is None or d < best[0]:
                        best = (d, deg, x - cx, y - cy)
            r += 0.25
        if best is None:
            raise SystemExit(f'{ref}: no room')
        fp.SetOrientationDegrees(best[1])
        fp.SetPosition(P.V(best[2], best[3]))
        occ.add(fp, side)
        print(f'{ref} placed at {100 + best[2]:.2f},{100 - best[3]:.2f} r{best[1]}, {best[0]:.2f} mm from its anchor')


def track(board, net, layer, w, a, b):
    t = pcbnew.PCB_TRACK(board)
    t.SetStart(v2(*a))
    t.SetEnd(v2(*b))
    t.SetLayer(layer)
    t.SetWidth(NM(w))
    t.SetNet(board.FindNet(net))
    t.SetLocked(True)
    board.Add(t)
    return t


def via(board, net, x, y, d=0.6):
    t = pcbnew.PCB_VIA(board)
    t.SetPosition(v2(x, y))
    t.SetWidth(NM(d))
    t.SetDrill(NM(0.3))
    t.SetNet(board.FindNet(net))
    t.SetLocked(True)
    board.Add(t)
    return t


CU3 = (pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu)


def hits(t, o, clr):
    """Copper or hole conflict between a track/via t and another track, via or pad o of another net."""
    for l in CU3:
        if t.IsOnLayer(l) and o.IsOnLayer(l) and t.GetEffectiveShape(l).Collide(o.GetEffectiveShape(l), NM(clr)):
            return True
    tv, ov = t.GetClass() == 'PCB_VIA', o.HasHole()
    if ov and any(t.IsOnLayer(l) and o.GetEffectiveHoleShape().Collide(t.GetEffectiveShape(l), NM(0.25)) for l in CU3):
        return True
    return tv and any(o.IsOnLayer(l) and t.GetEffectiveHoleShape().Collide(o.GetEffectiveShape(l), NM(0.25)) for l in CU3)


def gnd_vias(board):
    """Nearest spot for a 0.5 mm ground via beside each listed pin; only pads, holes, rule areas and locked
    copper block it, signal tracks give way."""
    pads = [p for f in board.GetFootprints() for p in f.Pads()]
    for ref, num in GND_VIA:
        pad = board.FindFootprintByReference(ref).FindPadByNumber(num)
        c, layer = pad.GetPosition(), B if pad.IsOnLayer(B) else F
        lock = [t for t in board.GetTracks() if t.IsLocked()]
        near = [p for p in pads if math.hypot(p.GetPosition().x - c.x, p.GetPosition().y - c.y) < NM(8)]
        done = False
        for d10 in range(12, 60):
            for k in range(24):
                a = 2 * math.pi * k / 24
                x, y = MM(c.x) + d10 / 20 * math.cos(a), MM(c.y) + d10 / 20 * math.sin(a)
                if not all(abs(u) < h for u, h in ((x - 100, P.PL.W / 2 - .7), (y - 100, P.PL.L / 2 - .7))):
                    continue
                if any(math.hypot(x - MM(h.x), y - MM(h.y)) < P.PL.RING + .3 for h in P.holes()):
                    continue
                if any(z.GetIsRuleArea() and z.GetDoNotAllowVias() and z.Outline().Collide(v2(x, y), NM(.26)) for z in board.Zones()):
                    continue
                t, s = via(board, GND, x, y, 0.5), track(board, GND, layer, 0.3, (MM(c.x), MM(c.y)), (x, y))
                bad = any(o.GetNetname() != GND and (hits(t, o, .21) or hits(s, o, .21)) for o in near + lock)
                bad = bad or any(p.GetDrillSize().x == 0 and p.GetEffectiveShape(F if p.IsOnLayer(F) else B).Collide(
                    pcbnew.SEG(t.GetPosition(), t.GetPosition()), NM(.25)) for p in near)
                bad = bad or any(o.HasHole() and o.GetEffectiveHoleShape().Collide(t.GetEffectiveHoleShape(), NM(.25)) for o in near + lock if o.HasHole())
                if not bad:
                    print(f'{ref}.{num}: ground via {d10 / 20:.2f} mm away')
                    done = True
                    break
                board.Delete(t)
                board.Delete(s)
            if done:
                break
        if not done:
            print(f'{ref}.{num}: NO ROOM for a ground via')


def main():
    comps = P.read_netlist()
    board = pcbnew.LoadBoard(str(PCB))
    for t in board.GetTracks():
        t.SetLocked(False)
    sync(board, comps)
    fps = {f.GetReference(): f for f in board.GetFootprints()}
    for ref, (x, y, deg) in FIXED.items():
        fp = fps[ref]
        if not fp.IsFlipped():
            P.flip(fp)
        fp.SetOrientationDegrees(deg)
        fp.SetPosition(v2(x, y))
    for t in list(board.GetTracks()):
        n, c = t.GetNetname().split('/')[-1], t.GetBoundingBox().GetCenter()
        if n in REROUTE or (n in ('GND', '3V3') and MM(c.x) > 98.5 and MM(c.y) > 122.4):
            board.Delete(t)
    for net, layer, w, pts in TRACKS:
        for a, b in zip(pts, pts[1:]):
            track(board, net, layer, w, a, b)
    for net, pts in VIAS:
        for x, y in pts:
            via(board, net, x, y)
    for net, pts in SMALL_VIAS:
        for x, y in pts:
            via(board, net, x, y, 0.5)
    search_place(board, fps, comps)
    gnd_vias(board)
    pads = [p for f in board.GetFootprints() for p in f.Pads()]
    lock = [t for t in board.GetTracks() if t.IsLocked()]
    for t in lock:                                    # the fixed copper itself must be legal
        for o in lock + pads:
            if o.GetNetCode() != t.GetNetCode() and hits(t, o, .15):
                print('CONFLICT', t.GetNetname(), '(%.2f,%.2f)' % (MM(t.GetStart().x), MM(t.GetStart().y)), 'with', o.GetNetname(),
                      '(%.2f,%.2f)' % (MM(o.GetPosition().x), MM(o.GetPosition().y)))
    n = 0
    for t in [t for t in board.GetTracks() if not t.IsLocked()]:
        if any(o.GetNetCode() != t.GetNetCode() and hits(t, o, .2) for o in lock) or \
           any(o.GetNetCode() != t.GetNetCode() and hits(t, o, .2 if o.GetNetname() in POWER else .15) for o in pads):
            board.Delete(t)
            n += 1
    print('signal tracks and vias cleared:', n)
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.Save(str(PCB))
    import rules
    rules.main()


if __name__ == '__main__':
    main()
