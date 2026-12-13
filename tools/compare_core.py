#!/usr/bin/env python3
"""Compare the C++ core with the Python tracker on saved picture pairs (plan Step 6 exit: within 0.01 mm).

    python3 tools/compare_core.py ~/parol6/data/register_*

Each pair goes through both versions from the raw pictures.  Also checks the live search (near the last markers)
against the whole-image search, and times everything.  Exit code 1 if a pose differs by more than --limit-mm or one
version gives a pose and the other does not.
"""
import argparse
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from p6v import geom  # noqa: E402
from p6v.core import CoreTracker  # noqa: E402
from p6v.cube import CubeSpec  # noqa: E402
from p6v.track import CubeTracker, StereoRig  # noqa: E402


def pairs(folders):
    for f in folders:
        for l in sorted(Path(f).expanduser().rglob('left_*.png')):
            r = l.with_name(l.name.replace('left_', 'right_'))
            if r.is_file():
                yield l, r


def corner_diff(a, b):
    """(largest corner difference px over shared markers, markers only one version found)"""
    worst, odd = 0.0, 0
    for x, y in zip(a, b):
        odd += len(set(x) ^ set(y))
        for i in set(x) & set(y):
            worst = max(worst, float(np.abs(np.asarray(x[i]) - y[i]).max()))
    return worst, odd


def pose_diff(p, q):
    """(mm, deg) between two poses, or None if not both are there."""
    if p.T_left_target is None or q.T_left_target is None:
        return None
    D = geom.inv(p.T_left_target) @ q.T_left_target
    return (1000 * float(np.linalg.norm(p.T_left_target[:3, 3] - q.T_left_target[:3, 3])),
            float(np.degrees(np.linalg.norm(geom.to_rvec(D)[0]))))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folders', nargs='+')
    ap.add_argument('--calib', default=str(ROOT / 'configs' / 'stereo_calibration.json'))
    ap.add_argument('--cube', default=str(ROOT / 'configs' / 'marker_cube.json'))
    ap.add_argument('--limit-mm', type=float, default=0.01)
    a = ap.parse_args()
    spec, rig = CubeSpec.load(a.cube), StereoRig.from_calibration(json.loads(Path(a.calib).read_text()))
    py, cc = CubeTracker(spec, rig), CoreTracker(spec, rig, full_every=10 ** 9)
    ms = {k: [] for k in ('python find', 'python pose', 'C++ find', 'C++ pose', 'C++ find near')}

    def timed(name, fn, *args, **kw):
        t = time.perf_counter()
        out = fn(*args, **kw)
        ms[name].append(1000 * (time.perf_counter() - t))
        return out

    n = n_ok = bad = 0
    mm, deg, px, near_mm = [], [], [], []
    for l, r in pairs(a.folders):
        L, R = cv2.imread(str(l), 0), cv2.imread(str(r), 0)
        if L is None or R is None or L.shape != R.shape:
            print(f'unreadable pair {l}')
            bad += 1
            continue
        n += 1
        dp, dc = timed('python find', py.detect_pair, L, R), timed('C++ find', cc.detect_pair, L, R)
        p, c = timed('python pose', py.estimate, L, R, dets=dp), timed('C++ pose', cc.estimate, L, R, dets=dc)
        w, odd = corner_diff(dp, dc)
        px.append(w)
        d = pose_diff(p, c)
        n_ok += p.ok
        if p.ok and d:
            mm.append(d[0])
            deg.append(d[1])
        if p.ok != c.ok or odd or (p.ok and d[0] > a.limit_mm):
            bad += 1
            print(f'DIFFERENT {l.parent.name}/{l.name}: corners {w:.4f} px, {odd} marker(s) in one only, '
                  f'pose {d}, python {p.summary()}, C++ {c.summary()}')
        # Live search: first call finds the markers, the second looks near them.
        cc.detect_next(L, R, restart=True)
        near = cc.estimate(L, R, dets=timed('C++ find near', cc.detect_next, L, R))
        if c.ok:
            near_mm.append(pose_diff(c, near)[0] if near.ok else float('inf'))
    if not n:
        sys.exit('no picture pairs found')
    print(f'{n} pairs, {n_ok} with a pose in the Python version, {bad} different')
    if mm:
        print(f'corners: largest difference {max(px):.2e} px')
        print(f'pose: median {np.median(mm):.2e} mm, largest {max(mm):.2e} mm / {max(deg):.2e} deg')
        q = np.array(near_mm)
        print(f'live search vs whole image: largest {q.max():.2e} mm, {(q > a.limit_mm).sum()} over {a.limit_mm} mm')
    for k, v in ms.items():
        print(f'  {k:14s} median {np.median(v):6.1f} ms  p95 {np.percentile(v, 95):6.1f}')
    sys.exit(1 if bad else 0)


if __name__ == '__main__':
    main()
