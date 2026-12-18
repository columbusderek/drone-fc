"""Route fc_rev_a.kicad_pcb in stages with Freerouting.

Run with KiCad's Python:
    "C:\\Program Files\\KiCad\\10.0\\bin\\python.exe" hw\\kicad\\gen\\route.py A [B C ...]

Each stage exports Specctra DSN with only that stage's nets (plus every net routed in earlier
stages, whose tracks are locked so Freerouting keeps them as they are), runs freerouting-cli,
imports the session and saves. Nets left out of a stage become netless obstacles for that run.
In1 is the solid GND plane (no routing; GND pads reach it by vias). In2 is a third signal layer:
3V3 is routed as tracks and the In2 3V3 pour fills around them after routing (two signal layers
were not enough once the critical nets were fixed: stage C stalled at 84 unrouted).

Stages, critical first (FC_HARDWARE.md 5.2):
  A  clock, VCAP, USB pair, buck loop and the 5 V rail
  B  IMU and its supply (without the external-IMU header), DShot through the 47R to J_ESC, SDMMC
  C  everything else
"""
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

import pcbnew

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
PCB = ROOT / 'fc_rev_a' / 'fc_rev_a.kicad_pcb'
WORK = ROOT / 'route'
FR = Path(r'C:/Users/colum/tools/freerouting/freerouting-cli.exe')

STAGES = {
    'A': dict(nets=['HSE_IN', 'HSE_OUT', 'VCAP1', 'VCAP2', 'USB_DP', 'USB_DM', 'VBUS', 'CC1', 'CC2',
                    '5V_IN', 'BUCK_SW', 'BUCK_FB', '5V_MAIN', 'LM_CE',
                    # wide-clearance nets go early, so later stages see their real clearances
                    '5V_EXT1', '5V_EXT2', 'VJET12', 'VBAT_ESC'],
              passes=40, timeout=1800),
    # IMU first without the (DNP) external-IMU header J3, so every line runs MCU to IMU directly;
    # the header branches are added in stage C
    'B': dict(nets=['IMU_SCK', 'IMU_MOSI', 'IMU_MISO', 'IMU_CS_ACC', 'IMU_CS_GYRO', 'IMU_INT_ACC',
                    'IMU_INT_GYRO', '3V3_IMU', 'IMU_LDO_OUT',
                    'DSHOT_M0', 'DSHOT_M1', 'DSHOT_M2', 'DSHOT_M3', 'ESC_S1', 'ESC_S2', 'ESC_S3', 'ESC_S4',
                    'SD_CK', 'SD_CK_C', 'SD_CMD', 'SD_D0', 'SD_D1', 'SD_D2', 'SD_D3'],
              drop_pins=['J3'], passes=40, timeout=2400),
    'C': dict(nets=None, passes=50, timeout=10800),
    # finish: stage C tracks stay movable (A, B and the stitching vias stay locked) so the
    # router can rearrange them to complete the last connections
    'D': dict(nets=None, passes=40, timeout=7200, keep_locks=True),
}
# Freerouting options: keep every track at its net-class width (no automatic neck-down into
# fine-pitch pads, which made 0.075 mm tracks), keep copper 0.35 mm from the edge (rule is 0.3)
FR_OPTS = ['--router.automatic_neckdown=false', '--router.copper_to_edge_clearance_um=350',
           '--gui.enabled=false', '--router.autorouter.explore_fallback_strategies=false',
           # The optimizer took 52 min for one pass on the full board and gained 1 connection.
           # The .ses is written only at the end, so a timeout there lost the whole stage.
           '--router.optimizer.enabled=false']


def short(n):
    n = str(n).strip('"')
    return n.split('/')[-1]


def block_end(t, i):
    """Index just past the balanced s-expression starting at t[i] == '('."""
    depth, q = 0, False
    for j in range(i, len(t)):
        c = t[j]
        if c == '"':
            q = not q
        elif not q and c == '(':
            depth += 1
        elif not q and c == ')':
            depth -= 1
            if depth == 0:
                return j + 1
    raise ValueError('unbalanced')


def filter_dsn(t, keep, drop=()):
    """Drop every net (and its class membership) whose short name is not in keep."""
    s = t.index('(network')
    e = block_end(t, s)
    net = t[s:e]
    out, i = [], 0
    for m in re.finditer(r'\((net|class) ', net):
        if m.start() < i:
            continue
        j = block_end(net, m.start())
        blk = net[m.start():j]
        out.append(net[i:m.start()])
        if m.group(1) == 'net':
            name = re.match(r'\(net ("[^"]*"|\S+)', blk).group(1)
            if short(name) in keep:
                for ref in drop:
                    blk = re.sub(r'\s' + re.escape(ref) + r'-\S+(?=[\s)])', '', blk)
                out.append(blk)
        else:
            head_end = blk.index('(circuit')
            toks = re.findall(r'"[^"]*"|[^\s()]+', blk[len('(class '):head_end])
            cname, members = toks[0], [x for x in toks[1:] if short(x) in keep]
            if members:
                out.append('(class ' + cname + ' ' + ' '.join(members) + '\n      ' + blk[head_end:])
        i = j
    out.append(net[i:])
    return t[:s] + ''.join(out) + t[e:]


def stage_nets(board, done, stage):
    names = {short(n) for n in board.GetNetsByName().keys() if str(n)}
    if STAGES[stage]['nets'] is None:
        return names
    want = set(STAGES[stage]['nets'])
    missing = want - names
    if missing:
        raise SystemExit(f'stage {stage}: no such nets {sorted(missing)}')
    return want | done


def routed_nets(board):
    return {short(t.GetNetname()) for t in board.GetTracks()}


def run(stage):
    WORK.mkdir(exist_ok=True)
    board = pcbnew.LoadBoard(str(PCB))
    done = routed_nets(board)
    if not STAGES[stage].get('keep_locks'):
        for t in board.GetTracks():
            t.SetLocked(True)
    keep = stage_nets(board, done, stage)
    dsn, ses = WORK / f'stage_{stage}.dsn', WORK / f'stage_{stage}.ses'
    assert pcbnew.ExportSpecctraDSN(board, str(dsn))
    t = dsn.read_text(encoding='utf-8')
    t, n = re.subn(r'(\(layer In1\.Cu\s+\(type )signal\)', r'\1power)', t)
    assert n == 1
    i = t.index('(plane 3V3 ')                 # the In2 pour is filled after routing, not a plane
    t = t[:i] + t[block_end(t, i):]
    for m in reversed(list(re.finditer(r'\(plane GND \(polygon (F|B)\.Cu', t))):   # outer pours (finish.py)
        t = t[:m.start()] + t[block_end(t, m.start()):]
    if STAGES[stage]['nets'] is not None:
        t = filter_dsn(t, keep, STAGES[stage].get('drop_pins', ()))
    dsn.write_text(t, encoding='utf-8')
    if ses.exists():
        ses.unlink()
    log = WORK / f'stage_{stage}.log'
    t0 = time.time()
    cmd = [str(FR), '-de', str(dsn), '-do', str(ses),
           f'--router.autorouter.max_passes={STAGES[stage]["passes"]}'] + FR_OPTS
    with open(log, 'w', encoding='utf-8') as f:
        try:
            proc = subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT)
            proc.wait(timeout=STAGES[stage]['timeout'])
        except subprocess.TimeoutExpired:
            # the CLI starts a child that outlives it: stop the whole tree of this process only
            subprocess.run(['taskkill', '/PID', str(proc.pid), '/T', '/F'], capture_output=True)
            print(f'stage {stage}: freerouting stopped at the {STAGES[stage]["timeout"]} s cap')
    print(f'stage {stage}: {len(keep)} nets, freerouting {time.time() - t0:.0f} s, log {log.name}')
    if not ses.exists():
        sys.exit('no session file written')
    before = len(board.GetTracks())
    assert pcbnew.ImportSpecctraSES(board, str(ses))
    fixed = set().union(*(STAGES[k]['nets'] for k in ('A', 'B'))) if STAGES[stage].get('keep_locks') else done
    for tr in board.GetTracks():
        if short(tr.GetNetname()) in fixed:
            tr.SetLocked(True)
    print(f'stage {stage}: tracks+vias {before} -> {len(board.GetTracks())}')
    pcbnew.ZONE_FILLER(board).Fill(board.Zones())
    board.Save(str(PCB))
    shutil.copy(PCB, WORK / f'after_{stage}.kicad_pcb')
    sys.path.insert(0, str(HERE))
    import rules
    rules.main()


if __name__ == '__main__':
    for st in sys.argv[1:] or ['A', 'B', 'C']:
        run(st)
