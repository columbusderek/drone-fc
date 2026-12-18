"""Finishing pass on the routed board (KiCad Python):  python finish.py

- GND pours on F.Cu and B.Cu around the routing (lowest priority), so pads that cannot have a via
  next to them (the IMU's GND pads sit inside its via keep-out) reach ground through copper
- stitching vias from those pours to the In1 GND plane on a 3 mm grid wherever a via fits
- stub vias: every GND or 3V3 pad still unconnected (from KiCad's DRC) gets a short track to the
  nearest spot where a via fits, reaching the In1 GND plane or the In2 3V3 pour
- refill all zones and save

route.py strips these outer pours from its Specctra export, so re-routing still works.
"""
import json
import math
import subprocess
import sys
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import pcb as P  # noqa: E402  (board geometry helpers)

PCB = HERE.parent / 'fc_rev_a' / 'fc_rev_a.kicad_pcb'
MM = pcbnew.FromMM


def outer_pours(board):
    have = {(z.GetLayer(), z.GetNetname()) for z in board.Zones() if not z.GetIsRuleArea()}
    for layer in (pcbnew.F_Cu, pcbnew.B_Cu):
        if (layer, 'GND') not in have:
            z = P.plane(board, 'GND', layer, priority=0)
            z.SetLocalClearance(MM(0.2))
            z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)


def free_for_via(board, pos, r):
    """True if a via of radius r at pos clears every pad, track, other via, hole and rule area."""
    for z in board.Zones():
        if z.GetIsRuleArea() and z.GetDoNotAllowVias() and z.Outline().Contains(pos):
            return False
    for t in board.GetTracks():
        if t.GetNetname() == 'GND' and t.GetClass() != 'PCB_VIA':
            continue
        if t.HitTest(pos, r):
            return False
    for f in board.GetFootprints():
        for p in f.Pads():
            if p.HitTest(pos, r):
                return False
        if f.GetCourtyard(pcbnew.F_CrtYd).Contains(pos) or f.GetCourtyard(pcbnew.B_CrtYd).Contains(pos):
            return False
    return True


def stitch(board, pitch=3.0):
    gnd = board.FindNet('GND')
    n = 0
    y = -P.PL.L / 2 + 2.0
    while y < P.PL.L / 2 - 1.5:
        x = -P.PL.W / 2 + 2.0
        while x < P.PL.W / 2 - 1.5:
            if abs(x) + abs(y) < P.PL.W / 2 + P.PL.L / 2 - P.PL.CHAMFER - 2.0:
                pos = P.V(x, y)
                if free_for_via(board, pos, MM(0.3 + 0.2 + 0.15)):
                    v = pcbnew.PCB_VIA(board)
                    v.SetPosition(pos)
                    v.SetWidth(MM(0.6))
                    v.SetDrill(MM(0.3))
                    v.SetNet(gnd)
                    v.SetLocked(True)
                    board.Add(v)
                    n += 1
            x += pitch
        y += pitch
    return n


KICAD_CLI = r'C:/Program Files/KiCad/10.0/bin/kicad-cli.exe'
CU = (pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu)


def unconnected_plane_pads():
    out = PCB.parent.parent / 'route' / 'finish_drc.json'
    subprocess.run([KICAD_CLI, 'pcb', 'drc', '--format', 'json', '-o', str(out), str(PCB)],
                   capture_output=True, check=False)
    d = json.loads(out.read_text(encoding='utf-8'))
    pads = set()
    for u in d['unconnected_items']:
        for it in u['items']:
            desc = it['description']
            if desc.startswith(('Pad ', 'PTH pad ')) and ('[GND]' in desc or '[3V3]' in desc):
                ref = desc.split(' of ')[1].split(' ')[0]
                num = desc.split('pad ' if desc.startswith('PTH') else 'Pad ')[1].split(' ')[0]
                pads.add((ref, num))
    return pads


def clear_at(board, pos, r, layers, net, tracks_only_layer=None):
    """No other-net copper within r of pos on the given layers, and no rule area forbidding it."""
    for z in board.Zones():
        if not z.GetIsRuleArea() or not z.Outline().Contains(pos):
            continue
        if tracks_only_layer is None and z.GetDoNotAllowVias():
            return False
        if tracks_only_layer is not None and z.GetDoNotAllowTracks() and z.IsOnLayer(tracks_only_layer):
            return False
    for t in board.GetTracks():
        if t.GetNetCode() == net:
            continue
        if t.GetClass() != 'PCB_VIA' and t.GetLayer() not in layers:
            continue
        if t.HitTest(pos, r):
            return False
    for f in board.GetFootprints():
        for p in f.Pads():
            if p.GetNetCode() == net and p.GetNetCode() > 0:
                continue
            if any(p.IsOnLayer(l) for l in layers) and p.HitTest(pos, r):
                return False
    return True


def stub_vias(board):
    fps = {f.GetReference(): f for f in board.GetFootprints()}
    added, failed = 0, []
    for ref, num in sorted(unconnected_plane_pads()):
        pad = next(p for p in fps[ref].Pads() if p.GetNumber() == num)
        net, layer = pad.GetNetCode(), (pcbnew.B_Cu if fps[ref].IsFlipped() else pcbnew.F_Cu)
        if pad.GetDrillSize().x > 0:
            continue                                   # through-hole pads already reach every layer
        c = pad.GetPosition()
        done = False
        for d10 in range(7, 36):                       # 0.7 .. 3.5 mm out
            d = d10 / 10
            for k in range(24):
                a = 2 * math.pi * k / 24
                pos = pcbnew.VECTOR2I(int(c.x + MM(d) * math.cos(a)), int(c.y + MM(d) * math.sin(a)))
                x, y = pcbnew.ToMM(pos.x) - 100, 100 - pcbnew.ToMM(pos.y)
                if abs(x) > P.PL.W / 2 - 0.8 or abs(y) > P.PL.L / 2 - 0.8:
                    continue
                if abs(x) + abs(y) > P.PL.W / 2 + P.PL.L / 2 - P.PL.CHAMFER - 1.2:
                    continue
                if not clear_at(board, pos, MM(0.3 + 0.2), CU, net):
                    continue
                steps = max(2, int(d / 0.1))
                ok = True
                for i in range(1, steps):
                    q = pcbnew.VECTOR2I(int(c.x + (pos.x - c.x) * i / steps), int(c.y + (pos.y - c.y) * i / steps))
                    if pad.HitTest(q, 0):
                        continue
                    if not clear_at(board, q, MM(0.125 + 0.15), (layer,), net, tracks_only_layer=layer):
                        ok = False
                        break
                if not ok:
                    continue
                t = pcbnew.PCB_TRACK(board)
                t.SetStart(c)
                t.SetEnd(pos)
                t.SetWidth(MM(0.25))
                t.SetLayer(layer)
                t.SetNetCode(net)
                board.Add(t)
                v = pcbnew.PCB_VIA(board)
                v.SetPosition(pos)
                v.SetWidth(MM(0.6))
                v.SetDrill(MM(0.3))
                v.SetNetCode(net)
                board.Add(v)
                added += 1
                done = True
                break
            if done:
                break
        if not done:
            failed.append(f'{ref}-{num}')
    return added, failed


def main():
    board = pcbnew.LoadBoard(str(PCB))
    outer_pours(board)
    print('stitching vias added:', stitch(board))
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.Save(str(PCB))
    board = pcbnew.LoadBoard(str(PCB))
    added, failed = stub_vias(board)
    print('stub vias added:', added, '; no room for:', ', '.join(failed) or 'none')
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.Save(str(PCB))
    import rules
    rules.main()


if __name__ == '__main__':
    main()
