"""Finishing pass on the routed board (KiCad Python):  python finish.py

- GND pours on F.Cu and B.Cu around the routing (lowest priority), so pads that cannot have a via
  next to them (the IMU's GND pads sit inside its via keep-out) reach ground through copper
- stitching vias from those pours to the In1 GND plane on a 3 mm grid wherever a via fits
- refill all zones and save

route.py strips these outer pours from its Specctra export, so re-routing still works.
"""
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


def main():
    board = pcbnew.LoadBoard(str(PCB))
    outer_pours(board)
    print('stitching vias added:', stitch(board))
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.Save(str(PCB))
    import rules
    rules.main()


if __name__ == '__main__':
    main()
