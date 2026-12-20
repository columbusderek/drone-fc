"""Camera motion between a route's still stops from the stop pictures alone: the truth when the arm is not good enough.

The method is p6v/stop_pose.py. The poses file only rules out impossible matches.

    python tools/stop_pictures.py <recording folder> <run> <stop poses .json>     -> stops_<run>.json in the folder

stop poses: {"plain": [T_world_left (4x4) per stop]}, e.g. configs/room_stops.json. Output per pair i-j: T (left camera
i <- j), n, med_px, sd_mm, sd_deg. Pairs with a large sd share too little of the scene; leave them out or weight by sd.
"""
import json
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2
import numpy as np

from p6v import geom, stop_pose
from p6v.vo import Rectifier

ROOT = Path(__file__).resolve().parents[1]


def rectifier(calib=ROOT / 'configs' / 'stereo_calibration.json'):
    r = Rectifier(json.loads(Path(calib).read_text()), 1.0)
    return r, geom.make_T(np.array(r.R1))                                  # and T (rectified <- left camera)


def run_marks(folder, run):
    """The last mark of each stop (a retried stop has two), in stop order."""
    marks = [json.loads(l) for l in open(Path(folder) / 'marks.jsonl') if l.strip()]
    last = {m['index']: m for m in marks if (m.get('meta') or {}).get('run') == run}
    return [last[k] for k in sorted(last)]


def run_points(folder, run, rect, workers=3):
    """{stop index: stereo points} of a run's stop pictures."""
    def job(m):
        pics = [cv2.imread(str(Path(folder) / run / f"mark_{m['index']:02d}_{e}.png"), 0) for e in ('left', 'right')]
        return (m['index'], stop_pose.points(*pics, rect)) if all(p is not None for p in pics) else None
    with ThreadPoolExecutor(workers) as ex:
        return dict(x for x in ex.map(job, run_marks(folder, run)) if x)


def pairs(P, guess, rect, RL, workers=3):
    """All pairs of stops: {'i-j': dict(T, n, med_px, sd_mm, sd_deg)}; guess: T_world_left per stop."""
    def job(ij):
        i, j = ij
        o = stop_pose.relative(P[i], P[j], RL @ geom.inv(guess[j]) @ guess[i] @ geom.inv(RL), rect)
        return f'{i}-{j}', o and dict(T=rect.to_left(o[0]).tolist(), n=o[1], med_px=o[2], sd_mm=o[3], sd_deg=o[4])
    ks = sorted(P)
    with ThreadPoolExecutor(workers) as ex:
        return {k: v for k, v in ex.map(job, [(i, j) for i in ks for j in ks if j > i]) if v}


def main():
    folder, run = Path(sys.argv[1]).expanduser(), sys.argv[2]
    guess = [np.array(t) for t in json.loads(Path(sys.argv[3]).read_text())['plain']]
    rect, RL = rectifier()
    P = run_points(folder, run, rect)
    print('stereo points per stop', [len(P[k][0]) for k in sorted(P)])
    out = pairs(P, guess, rect, RL)
    for k, v in out.items():
        print(k, v['n'], 'med %.2f px, sd %.2f mm %.3f deg' % (v['med_px'], v['sd_mm'], v['sd_deg']))
    (folder / f'stops_{run}.json').write_text(json.dumps(out))


if __name__ == '__main__':
    main()
