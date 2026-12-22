#!/usr/bin/env python3
"""Where the marker labels really sit on the cube, from saved stereo pictures that show two or more faces.

    python3 tools/calibrate_cube.py ~/parol6/data/register_* [--write]

Each label keeps its printed size and shape and gets its own small turn and shift (6 numbers); every picture gets its
own cube pose; all are fitted together to the corners seen in both eyes.  The cube frame stays the drawn one on average
(weak prior).  Prints the fit before/after and a check on folders left out of the fit; --write stores the corners in
configs/marker_cube.json (`measured_corners_m`).  Redo it if a label or the cube is replaced.
"""
import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from p6v import geom  # noqa: E402
from p6v.cube import CubeSpec, detect  # noqa: E402
from p6v.track import CubeTracker, StereoRig  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
PRIOR_DEG, PRIOR_M = 4.0, 0.004


def moved(nominal, P):
    """Corners with each label turned (about its centre) and shifted by its row of P (rad, m)."""
    out = {}
    for p, i in zip(P, sorted(nominal)):
        c = nominal[i].mean(0)
        out[i] = (nominal[i] - c) @ cv2.Rodrigues(p[:3].copy())[0].T + c + p[3:]
    return out


def residuals(tracker, model, views):
    """Fit every view's pose; per-view RMS (px)."""
    tracker.model = model
    out = []
    for v in views:
        T, _ = tracker.initial(v['l'], v['r'])
        v['T'], r = tracker.refine(T, v['l'], v['r'])
        out.append(np.sqrt(2 * np.mean(r ** 2)))
    return np.array(out)


def fit(tracker, nominal, views, iters=10):
    """Label turns/shifts; the view poses are eliminated (Gauss-Newton, Schur complement, Huber at 1 px)."""
    ids = sorted(nominal)
    m = 6 * len(ids)
    P = np.zeros((len(ids), 6))
    prior = np.diag(np.tile([1 / np.radians(PRIOR_DEG)] * 3 + [1 / PRIOR_M] * 3, len(ids)) ** 2.)
    for _ in range(iters):
        model = moved(nominal, P)
        residuals(tracker, model, views)
        A, b = prior.copy(), -prior @ P.ravel()
        for v in views:
            g, T = sorted(v['l']), v['T']
            M = np.vstack([model[i] for i in g])
            rv, tv = [x.reshape(3, 1) for x in geom.to_rvec(T)]
            r, J = tracker._res_jac(rv, tv, M, np.vstack([v['l'][i] for i in g]), M, np.vstack([v['r'][i] for i in g]))
            Jm = np.zeros((len(r), m))
            for a in range(2 * len(M)):
                k = ids.index(g[(a % len(M)) // 4])
                x, y, z = M[a % len(M)] - nominal[ids[k]].mean(0) - P[k, 3:]
                d = J[2 * a:2 * a + 2, 3:6] @ T[:3, :3]
                Jm[2 * a:2 * a + 2, 6 * k:6 * k + 3] = -d @ np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
                Jm[2 * a:2 * a + 2, 6 * k + 3:6 * k + 6] = d
            w = np.repeat(1 / np.sqrt(np.maximum(1, np.hypot(r[0::2], r[1::2]))), 2)
            r, J, Jm = r * w, J * w[:, None], Jm * w[:, None]
            Jm = Jm - J @ np.linalg.solve(J.T @ J, J.T @ Jm)
            A += Jm.T @ Jm
            b -= Jm.T @ r
        s = np.linalg.solve(A, b).reshape(-1, 6)
        for k in range(len(ids)):
            P[k, :3] = cv2.Rodrigues(cv2.Rodrigues(s[k, :3].copy())[0] @ cv2.Rodrigues(P[k, :3].copy())[0])[0].ravel()
            P[k, 3:] += s[k, 3:]
        if np.abs(s).max() < 1e-6:
            break
    return P


def load_views(spec, tracker, folders):
    """Pictures with two or more markers that both eyes see well; {'l','r': corners, 'group': folder}."""
    views = []
    for folder in folders:
        for left in sorted(Path(folder).expanduser().rglob('left_*.png')):
            pair = [cv2.imread(str(p), 0) for p in (left, left.with_name(left.name.replace('left_', 'right_')))]
            if any(p is None for p in pair):
                continue
            dl, dr = [detect(spec, p) for p in pair]
            if len(set(dl) & set(dr)) < 2:
                continue
            T, _ = tracker.initial(dl, dr)
            dl, dr = tracker._visible(T, dl), tracker._visible(T, dr, tracker.rig.T_rl)
            g = [i for i in set(dl) & set(dr) if tracker.marker_fit(T, i, dl, dr) < 1.0]
            if len(g) >= 2:
                views.append(dict(l={i: dl[i] for i in g}, r={i: dr[i] for i in g}, group=str(folder)))
    return views


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folders', nargs='+')
    ap.add_argument('--cube', type=Path, default=ROOT / 'configs' / 'marker_cube.json')
    ap.add_argument('--calib', type=Path, default=ROOT / 'configs' / 'stereo_calibration.json')
    ap.add_argument('--write', action='store_true')
    a = ap.parse_args()
    spec = CubeSpec.load(a.cube)
    nominal = spec.nominal_corners()
    spec.measured_corners_m = None
    tracker = CubeTracker(spec, StereoRig.from_calibration(json.loads(a.calib.read_text())))
    views = load_views(spec, tracker, a.folders)
    seen = {i for v in views for i in v['l']}
    print(f'{len(views)} pictures with two or more markers')
    if len(views) < 30 or seen != set(nominal):
        sys.exit('not enough pictures, or a marker never seen with another one')
    text = lambda r: f'median {np.median(r):.2f}, 90% {np.percentile(r, 90):.2f}, worst {r.max():.2f} px'
    print('as drawn:', text(residuals(tracker, nominal, views)))
    P = fit(tracker, nominal, views)
    best = moved(nominal, P)
    print('measured:', text(residuals(tracker, best, views)))
    for p, i in zip(P, sorted(nominal)):
        print(f'  marker {i}: turned {np.degrees(p[:3]).round(2)} deg, shifted {(1000 * p[3:]).round(2)} mm')
    groups = sorted({v['group'] for v in views})
    for part in (0, 1):
        train = [v for v in views if groups.index(v['group']) % 2 == part]
        test = [v for v in views if groups.index(v['group']) % 2 != part]
        if len(train) >= 30 and test:
            print(f'check: fitted on {len(train)}, tested on the other {len(test)}:',
                  text(residuals(tracker, moved(nominal, fit(tracker, nominal, train)), test)))
    if a.write:
        spec.measured_corners_m = {str(i): c.round(7).tolist() for i, c in best.items()}
        spec.save(a.cube)
        print('wrote', a.cube)


if __name__ == '__main__':
    main()
