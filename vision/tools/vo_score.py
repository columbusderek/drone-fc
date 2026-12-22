"""Score VO runs against a reference run, and VO while the camera stands still (parol6-generic/docs/SESSION_MOVERS_LIGHT.md).

    python3 tools/vo_score.py <recording folder> [--ref RUN] [--run RUN ...] [--base RUN=mm,deg] [--hold RUN ...]

Run tools/vo_run.py on every run first (it writes vo_<run>.json; a hold has no marks: give it --from-seq and --to-seq).

--ref   the route with nothing moving. Its stop pictures (stop_pose.py) give the camera's true motion between the stops.
--run   other runs of the same stops. Their own pictures must agree with the reference's to --same mm and deg at every
        stop (what moved falls out as outliers); if not, that run is scored on its own pictures. A stop whose pictures
        cannot be compared at all is named: there the score trusts the arm to have come back.
        Passes with no frame lost and an error over the stops of at most --factor x the reference's.
--base  for a run at another speed: its own error without disturbance (mm,deg), used in place of the reference's.
--hold  the camera stood still: everything VO reports is error. Judged on its 0.5 s running median, from its first
        0.5 s: the farthest it went must stay under --hold-mm and --hold-deg.
Errors are of the left camera, seen from stop 0. Writes score.json in the folder; the exit code is 0 if all passed.
"""
import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import cv2
import numpy as np

import stop_pictures as SP
from p6v import geom, stop_pose

GUESS = SP.ROOT / 'configs' / 'room_stops.json'
HALF_S = 25                                                                # frames in 0.5 s


def off(A, B):
    """(mm, deg) between two poses."""
    return 1000 * np.linalg.norm(A[:3, 3] - B[:3, 3]), np.degrees(geom.rotation_angle(A[:3, :3].T @ B[:3, :3]))


def rms(e):
    return np.sqrt((np.asarray(e, float) ** 2).mean(0))


def load_vo(folder, run):
    """Poses per frame of the left camera (4x4, world = first frame), the frame numbers and the file itself."""
    p = Path(folder) / f'vo_{run}.json'
    if not p.exists():
        raise SystemExit(f'{p.name} missing: run tools/vo_run.py on {run} first')
    d = json.loads(p.read_text())
    R = geom.make_T(np.array(d['R1']))
    T = np.tile(np.eye(4), (len(d['frames']), 1, 1))
    T[:, :3] = np.array([f['T'] for f in d['frames']], float).reshape(-1, 3, 4)
    return np.array([f['seq'] for f in d['frames']]), geom.inv(R) @ T @ R, d


def at_stops(folder, run, stops):
    """VO's pose at each stop from stop 0, and its frame counts."""
    seq, T, d = load_vo(folder, run)
    marks = {m['index']: m['frame'] for m in d['marks']}
    missing = [k for k in stops if k not in marks]
    if missing:
        raise SystemExit(f'{run}: no mark at stops {missing}')
    V = [T[np.argmin(np.abs(seq - marks[k]))] for k in stops]
    p = T[::5, :3, 3]
    return [geom.inv(V[0]) @ v for v in V], dict(frames=len(seq), lost=sum(not f['ok'] for f in d['frames']),
                                                 low=sum(bool(f.get('low')) for f in d['frames']),
                                                 path_mm=1000 * float(np.linalg.norm(np.diff(p, axis=0), axis=1).sum()))


def truth(folder, run, guess, rect, RL, P=None):
    """Poses of a run's stops from its pictures (pairs kept in stops_<run>.json)."""
    f = Path(folder) / f'stops_{run}.json'
    if f.exists():
        pr = json.loads(f.read_text())
    else:
        pr = SP.pairs(P or SP.run_points(folder, run, rect), guess, rect, RL)
        f.write_text(json.dumps(pr))
    return stop_pose.graph(pr, guess)


def came_back(PA, PB, rect):
    """{stop: (mm, deg)} between the same stop of two runs, None where the pictures do not say."""
    out = {}
    for k in sorted(PA):
        o = stop_pose.relative(PA[k], PB[k], np.eye(4), rect, gates=(40, 25, 6)) if k in PB else None
        out[k] = off(np.eye(4), o[0]) if o and o[3] < 3 else None
    return out


def hold_drift(T):
    """(farthest mm, deg; at the end mm, deg) of a camera that stood still, on the 0.5 s running median."""
    if len(T) < 2 * HALF_S:
        raise ValueError('a hold needs at least 1 s of frames')
    n = len(T) // HALF_S
    med = []
    for w in np.array_split(np.arange(n * HALF_S), n):
        rv = np.array([cv2.Rodrigues(T[w[0], :3, :3].T @ T[i, :3, :3])[0].ravel() for i in w])
        med.append(T[w[0]] @ geom.from_rvec(np.median(rv, 0), [0, 0, 0]))
        med[-1][:3, 3] = np.median(T[w, :3, 3], 0)
    e = np.array([off(med[0], m) for m in med])
    return (*e.max(0), *e[-1])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder')
    ap.add_argument('--ref')
    ap.add_argument('--run', action='append', default=[])
    ap.add_argument('--base', action='append', default=[], metavar='RUN=MM,DEG')
    ap.add_argument('--hold', action='append', default=[])
    ap.add_argument('--guess', default=str(GUESS), help='rough stop poses {"plain": [T_world_left]}')
    ap.add_argument('--factor', type=float, default=1.5)
    ap.add_argument('--same', type=float, nargs=2, default=(3., .3), metavar=('MM', 'DEG'))
    ap.add_argument('--hold-mm', type=float, default=3.)
    ap.add_argument('--hold-deg', type=float, default=.2)
    a = ap.parse_args(argv)
    folder, res, ok_all = Path(a.folder).expanduser(), {}, True
    base = {k: tuple(map(float, v.split(','))) for k, v in (b.split('=') for b in a.base)}
    if a.run and not a.ref:
        ap.error('--run needs --ref')
    if set(base) - set(a.run):
        ap.error(f'--base for a run not given with --run: {sorted(set(base) - set(a.run))}')
    if not a.ref and not a.hold:
        ap.error('nothing to score: give --ref or --hold')
    for h in a.hold:
        T, d = load_vo(folder, h)[1:]
        lost, (mm, deg, emm, edeg) = sum(not f['ok'] for f in d['frames']), hold_drift(T)
        ok = bool(mm < a.hold_mm and deg < a.hold_deg)
        ok_all &= ok
        res[h] = dict(kind='hold', ok=ok, seconds=round(len(T) / 50, 1), lost=lost, far_mm=mm, far_deg=deg, end_mm=emm, end_deg=edeg)
        print(f"{'PASS' if ok else 'FAIL'}  still camera, {h}: {len(T) / 50:.0f} s, went {mm:.1f} mm {deg:.2f} deg, ended at "
              f'{emm:.1f} mm {edeg:.2f} deg, {lost} frames lost')
    if a.ref:
        rect, RL = SP.rectifier()
        guess = [np.array(t) for t in json.loads(Path(a.guess).read_text())['plain']]
        PA = SP.run_points(folder, a.ref, rect)
        stops = sorted(PA)
        if stops != list(range(len(guess))):
            raise SystemExit(f'{a.ref}: stop pictures {stops}, but {len(guess)} stops in {a.guess}')
        G, sd = truth(folder, a.ref, guess, rect, RL, PA)
        print(f'truth from {a.ref}: sd up to {sd[:, 0].max():.1f} mm {sd[:, 1].max():.2f} deg')
        ref_rms = None
        for run in [a.ref] + [r for r in a.run if r != a.ref]:
            t, how, back = G, 'reference pictures', None
            if run != a.ref:
                PB = SP.run_points(folder, run, rect)
                back = came_back(PA, PB, rect)
                unseen = [k for k in stops if back.get(k) is None]
                worst = np.max([v for v in back.values() if v] or [(0., 0.)], axis=0)
                how += f', same stops to {worst[0]:.1f} mm {worst[1]:.2f} deg' + (f', stops {unseen} not comparable' if unseen else '')
                if worst[0] > a.same[0] or worst[1] > a.same[1]:
                    try:
                        t, how = truth(folder, run, G, rect, RL, PB)[0], f'own pictures (stops differ by {worst[0]:.1f} mm {worst[1]:.2f} deg)'
                    except ValueError as exc:
                        how = f'NO TRUTH: stops differ by {worst[0]:.1f} mm {worst[1]:.2f} deg and {exc}'
                        t = None
            V, n = at_stops(folder, run, stops)
            if t is None:
                ok_all = False
                res[run] = dict(kind='route', ok=False, truth=how, **n)
                print(f'????  {run}: {how}')
                continue
            e = np.array([off(x, v) for x, v in zip(t, V)][1:])
            r = rms(e)
            lim = None
            if run == a.ref:
                ref_rms, ok, text = r, n['lost'] == 0, 'the reference'
            else:
                lim = a.factor * np.array(base.get(run, ref_rms))
                ok, text = bool(n['lost'] == 0 and (r <= lim).all()), f'limit {lim[0]:.1f} mm {lim[1]:.2f} deg'
            ok_all &= ok
            k = int(np.argmax(e[:, 0]))
            res[run] = dict(kind='route', ok=bool(ok), rms_mm=r[0], rms_deg=r[1], limit=None if lim is None else lim.tolist(), truth=how,
                            per_stop=e.tolist(), came_back=back and {str(s): v for s, v in back.items()}, **n)
            print(f"{'PASS' if ok else 'FAIL'}  {run}: {r[0]:.1f} mm {r[1]:.2f} deg ({text}), worst stop {stops[k + 1]} {e[k, 0]:.1f} mm, "
                  f"{n['lost']} of {n['frames']} frames lost, {n['low']} on few points, path {n['path_mm']:.0f} mm; {how}")
    (folder / 'score.json').write_text(json.dumps(res, indent=1, default=float))
    return 0 if ok_all else 1


if __name__ == '__main__':
    sys.exit(main())
