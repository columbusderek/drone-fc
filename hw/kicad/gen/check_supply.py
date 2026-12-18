"""Resistance of the best single copper path from the source of a supply net to each of its pads
(KiCad Python). Pour islands count as zero ohm, so this finds thin track runs, not pour losses."""
import heapq
import sys
from pathlib import Path

import pcbnew

PCB = Path(__file__).resolve().parents[1] / 'fc_rev_a' / 'fc_rev_a.kicad_pcb'
MM = pcbnew.ToMM
CU = [pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu]
SHEET = {pcbnew.F_Cu: 0.5e-3, pcbnew.B_Cu: 0.5e-3, pcbnew.In2_Cu: 1.1e-3}      # ohm per square, 1 oz / 0.5 oz


def paths(b, net, ref, num):
    items = [('trk', t) for t in b.GetTracks() if t.GetNetname() == net]
    items += [('pad', p) for f in b.GetFootprints() for p in f.Pads() if p.GetNetname() == net]
    for z in b.Zones():
        if z.GetNetname() == net and not z.GetIsRuleArea():
            for l in CU:
                if z.IsOnLayer(l):
                    ps = z.GetFilledPolysList(l)
                    items += [('zone', (l, ps.Outline(i))) for i in range(ps.OutlineCount())]
    res, adj = [], [[] for _ in items]
    for k, x in items:
        via = k == 'trk' and x.GetClass() == 'PCB_VIA'
        res.append(1e-3 if via else MM(x.GetLength()) / MM(x.GetWidth()) * SHEET[x.GetLayer()] if k == 'trk' else 0)

    def touch(a, c):
        (ka, x), (kc, y) = a, c
        if ka == 'zone' and kc == 'zone':
            return False
        if ka == 'zone':
            x, y, ka, kc = y, x, kc, ka
        if kc == 'zone':
            l, chain = y
            if not x.IsOnLayer(l):
                return False
            pts = [x.GetPosition()] if ka == 'pad' or x.GetClass() == 'PCB_VIA' else [x.GetStart(), x.GetEnd()]
            if any(chain.PointInside(p) for p in pts):
                return True
            return ka == 'pad' and any(x.HitTest(chain.CPoint(i)) for i in range(chain.PointCount()))
        return any(x.IsOnLayer(l) and y.IsOnLayer(l) and x.GetEffectiveShape(l).Collide(y.GetEffectiveShape(l), 0) for l in CU)

    for i in range(len(items)):
        for j in range(i):
            if touch(items[i], items[j]):
                adj[i].append(j)
                adj[j].append(i)
    src = next(i for i, (k, x) in enumerate(items) if k == 'pad' and x.GetNumber() == num and x.GetParentFootprint().GetReference() == ref)
    d, q = {src: 0}, [(0, src)]
    while q:
        g, i = heapq.heappop(q)
        if g > d[i]:
            continue
        for j in adj[i]:
            if g + res[j] < d.get(j, 1e9):
                d[j] = g + res[j]
                heapq.heappush(q, (d[j], j))
    return sorted(((d.get(i, 1e9) * 1000, f'{x.GetParentFootprint().GetReference()}.{x.GetNumber()}')
                   for i, (k, x) in enumerate(items) if k == 'pad'), reverse=True)


if __name__ == '__main__':
    b = pcbnew.LoadBoard(str(PCB))
    for net, ref, num in (('3V3', 'L1', sys.argv[1] if len(sys.argv) > 1 else '2'),):
        r = paths(b, net, ref, num)
        print(net, 'from', ref, ':', ', '.join(f'{n} {v:.0f}' for v, n in r), 'mohm')
