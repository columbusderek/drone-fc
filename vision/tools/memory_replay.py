"""Run the landmark memory (p6v/memory.py) over recorded flights (euroc_score.py --dump), many settings in little time.

  python3 tools/memory_replay.py flight.pkl [...] [--set look_n=5] [--json out.json]"""
import argparse
import json
import pickle
import sys
import time
from collections import Counter
from pathlib import Path

import cv2
import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parent)]
from euroc_score import align, remember, score  # noqa: E402
from p6v import geom  # noqa: E402
from p6v.memory import Memory, MemorySettings  # noqa: E402


def replay(d, st):
    mem, out, P, ms = Memory(d['K'], d['b'], st), [], [], [0.]
    pic = lambda b: cv2.imdecode(b, cv2.IMREAD_GRAYSCALE)
    for e in d['tape']:
        if 'up' in e:
            e = dict(e, img=None if e['img'] is None else pic(e['img']), left=[dict(v, img=pic(v['img'])) for v in e['left']])
            t0 = time.perf_counter()
            out.append(remember(mem, e).copy())
            if e['img'] is not None:
                ms.append(1000 * (time.perf_counter() - t0))
        else:
            out.append(e['T'])
        P.append(mem.P.copy())
    return mem, np.array(out), np.array(P), ms


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('flights', nargs='+'); ap.add_argument('--set', action='append', default=[]); ap.add_argument('--json')
    a = ap.parse_args()
    cv2.setNumThreads(1)
    st, keep = MemorySettings(), {}
    for k, v in (kv.split('=', 1) for kv in a.set):
        setattr(st, k, type(getattr(st, k))(float(v)))
    for name in a.flights:
        d = pickle.loads(Path(name).read_bytes())
        Ci = geom.inv(d['C'])
        sc = lambda T: score(d['t'], T @ Ci, d['gt'], d['G'])
        T0 = np.array([e['T'] for e in d['tape']])
        mem, T1, P, ms = replay(d, st)
        s0, s1 = sc(T0), sc(T1)
        i = np.clip(np.searchsorted(d['gt'], d['t']), 0, len(d['gt']) - 1)
        G = d['G'][i][:, :3, 3]
        sd = np.sqrt(np.trace(P[:, :3, :3], axis1=1, axis2=2))
        # honest? error, whole path laid on the truth, over what the memory claims (1 cm for the truth): 1 = as claimed
        e, times = [], None
        for T in (T0, T1):
            Q = (T @ Ci)[:, :3, 3]
            n = next((k for k, x in enumerate(d['tape']) if 'up' in x), 0)
            R, h = align(Q[n:], G[n:])
            x = (Q @ R.T + h - G) @ R
            e.append(np.linalg.norm(x, axis=1))
            times = np.sqrt([max(0, y @ np.linalg.solve(p[:3, :3] + 1e-4 * np.eye(3), y)) / 3 for y, p in zip(x[n:], P[n:])])
        used = [q for q in mem.log if 'used' in q]
        print(f"{Path(name).stem:26s} {100 * s0['ate_m']:6.1f} -> {100 * s1['ate_m']:5.1f} cm (max {100 * s0['max_m']:.0f} -> {100 * s1['max_m']:.0f}) | views {len(mem.views)}, "
              f"looks {len(mem.log)}, used {len(used)}, why not {dict(Counter(q.get('why', '?').split()[0] for q in mem.log if 'used' not in q))} | "
              f"claim median {100 * np.median(sd):.1f} cm, real/claimed median {np.median(times):.2f}, beyond 2: {100 * np.mean(times > 2):.1f} %, 3: {100 * np.mean(times > 3):.1f} % | step {np.median([q['off_mm'] for q in used] or [0]):.0f} mm, chi {np.median([q['chi'] for q in used] or [0]):.1f} | "
              f"ms per keyframe {np.median(ms):.0f}, 95% {np.percentile(ms, 95):.0f}", flush=True)
        keep[Path(name).stem] = dict(before=s0['ate_m'], after=s1['ate_m'], e0=e[0].round(4).tolist(), e1=e[1].round(4).tolist(), sd=sd.round(4).tolist(), t=d['t'].round(3).tolist(), log=mem.log)
    if a.json:
        Path(a.json).write_text(json.dumps(keep))


if __name__ == '__main__':
    main()
