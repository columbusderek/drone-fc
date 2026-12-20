"""VO scoring (tools/vo_score.py, p6v/stop_pose.py): made-up stops and VO paths with known errors."""
import contextlib
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
import numpy as np
import vo_score as V
from p6v import geom, stop_pose

RECT = SimpleNamespace(K=np.array([[900., 0, 640], [0, 900., 400], [0, 0, 1]]), baseline=.15)


def pose(deg, mm):
    return geom.make_T(geom.rot_xyz(*np.radians(deg)), np.array(mm) / 1000)


def seen(X, desc, rng, px=.2):
    """stereo points (p6v.stop_pose.points) of scene points X in the camera frame"""
    K, f, b = RECT.K, 900., RECT.baseline
    u = np.c_[f * X[:, 0] / X[:, 2] + K[0, 2], f * X[:, 1] / X[:, 2] + K[1, 2], f * (X[:, 0] - b) / X[:, 2] + K[0, 2]] + rng.normal(0, px, (len(X), 3))
    z = f * b / (u[:, 0] - u[:, 2])
    return np.c_[(u[:, 0] - K[0, 2]) * z / f, (u[:, 1] - K[1, 2]) * z / f, z], u, desc


def write_vo(folder, run, poses, marks=(), lost=()):
    """vo_<run>.json with these left-camera poses (R1 = a small turn, as in the real calibration)"""
    R1 = geom.rot_xyz(.004, -.003, .002)
    R = geom.make_T(R1)
    fr = [dict(seq=100 + i, t=i / 50, T=(R @ T @ geom.inv(R))[:3].ravel().tolist(), ok=i not in lost, kf=False) for i, T in enumerate(poses)]
    (Path(folder) / f'vo_{run}.json').write_text(json.dumps(dict(R1=R1.tolist(), frames=fr, marks=[dict(index=k, frame=100 + i) for k, i in enumerate(marks)])))


def main(*argv):
    with contextlib.redirect_stdout(io.StringIO()) as out:
        code = V.main(list(map(str, argv)))
    return code, out.getvalue()


class StopPose(unittest.TestCase):
    def test_moved_things_fall_out(self):
        rng = np.random.default_rng(0)
        X = np.c_[rng.uniform(-.9, .9, 400), rng.uniform(-.5, .5, 400), rng.uniform(1.2, 2.5, 400)]
        desc = rng.normal(0, 100, (400, 128)).astype(np.float32)
        T = pose((1, 3, -2), (40, -20, 30))                                 # camera B <- A
        XB = geom.apply(T, X)
        XB[:140] += [.015, 0, 0]                                            # a third of the points slid 15 mm together
        o = stop_pose.relative(seen(X, desc, rng), seen(XB, desc, rng), np.eye(4), RECT, gates=(110, 25, 6))
        mm, deg = V.off(geom.inv(T), o[0])
        self.assertLess(mm, 1.5)
        self.assertLess(deg, .06)

    def test_too_little_shared(self):
        rng = np.random.default_rng(1)
        X = np.c_[rng.uniform(-.5, .5, (60, 2)), rng.uniform(1.2, 2, 60)]
        a, b = (seen(X, rng.normal(0, 100, (60, 128)).astype(np.float32), rng) for _ in range(2))
        self.assertIsNone(stop_pose.relative(a, b, np.eye(4), RECT))

    def test_graph(self):
        rng = np.random.default_rng(2)
        P = [np.eye(4)] + [pose(rng.uniform(-20, 20, 3), rng.uniform(-300, 300, 3)) for _ in range(4)]
        noisy = lambda T, mm, deg: T @ pose(rng.normal(0, deg, 3), rng.normal(0, mm, 3))
        pairs = {f'{i}-{j}': dict(T=noisy(geom.inv(P[i]) @ P[j], .5, .02).tolist(), sd_mm=1., sd_deg=.04, med_px=.3)
                 for i in range(5) for j in range(i + 1, 5)}
        pairs['0-2']['T'] = noisy(P[2], 60, 3).tolist()                     # one pair badly wrong
        G, sd = stop_pose.graph(pairs, [noisy(T, 20, 1) for T in P])
        self.assertLess(max(V.off(a, b)[0] for a, b in zip(G, P)), 3)
        self.assertLess(max(V.off(a, b)[1] for a, b in zip(G, P)), .15)
        with self.assertRaises(ValueError):                                 # nothing ties stop 4 to the rest
            stop_pose.graph({k: v for k, v in pairs.items() if '4' not in k}, P)


class Score(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.d = Path(self.tmp.name)

    def test_hold(self):
        rng = np.random.default_rng(3)
        jitter = lambda: pose(rng.normal(0, .05, 3), rng.normal(0, .8, 3))
        write_vo(self.d, 'still', [jitter() for _ in range(500)])
        write_vo(self.d, 'away_and_back', [pose((0, 0, 0), (8 * np.sin(np.pi * i / 500), 0, 0)) @ jitter() for i in range(500)])
        write_vo(self.d, 'turns', [pose((0, .5 * i / 500, 0), (0, 0, 0)) for i in range(500)])
        self.assertEqual(main(self.d, '--hold', 'still')[0], 0)
        code, text = main(self.d, '--hold', 'still', '--hold', 'away_and_back', '--hold', 'turns')
        r = json.loads((self.d / 'score.json').read_text())
        self.assertEqual((code, [r[k]['ok'] for k in ('still', 'away_and_back', 'turns')]), (1, [True, False, False]), text)
        self.assertAlmostEqual(r['away_and_back']['far_mm'], 8, delta=.6)
        self.assertLess(r['away_and_back']['end_mm'], 1.5)

    def test_routes(self):
        """Reference 4 mm wrong at every stop; a good run, a bad one, one with a lost frame, one with its own base."""
        rng = np.random.default_rng(4)
        P = [np.eye(4)] + [pose(rng.uniform(-10, 10, 3), rng.uniform(-100, 100, 3)) for _ in range(3)]
        X = np.c_[rng.uniform(-.9, .9, 500), rng.uniform(-.5, .5, 500), rng.uniform(1.5, 2.5, 500)]
        desc = rng.normal(0, 100, (500, 128)).astype(np.float32)
        shot = {r: {i: seen(geom.apply(geom.inv(T), X), desc, rng) for i, T in enumerate(P)} for r in ('ref', 'good', 'bad', 'lost', 'fast')}
        (self.d / 'guess.json').write_text(json.dumps(dict(plain=[T.tolist() for T in P])))
        for run, mm, lost in (('ref', 4, ()), ('good', 5, ()), ('bad', 9, ()), ('lost', 4, (7,)), ('fast', 9, ())):
            write_vo(self.d, run, [x for T in [P[0]] + [T @ pose((0, 0, 0), (mm, 0, 0)) for T in P[1:]] for x in [T] * 5], (2, 7, 12, 17), lost)
        rect = SimpleNamespace(K=RECT.K, baseline=.15, to_left=lambda M: M)
        keep = V.SP.rectifier, V.SP.run_points
        V.SP.rectifier, V.SP.run_points = lambda *a: (rect, np.eye(4)), lambda folder, run, rect, workers=3: shot[run]
        try:
            code, text = main(self.d, '--guess', self.d / 'guess.json', '--ref', 'ref', '--run', 'good', '--run', 'bad', '--run', 'lost',
                              '--run', 'fast', '--base', 'fast=8,1')
        finally:
            V.SP.rectifier, V.SP.run_points = keep
        r = json.loads((self.d / 'score.json').read_text())
        self.assertEqual({k: v['ok'] for k, v in r.items()}, dict(ref=True, good=True, bad=False, lost=False, fast=False if r['fast']['rms_deg'] > 1.5 else True), text)
        self.assertEqual(code, 1)
        self.assertAlmostEqual(r['ref']['rms_mm'], 4, delta=1.2)
        self.assertEqual(r['lost']['lost'], 1)
        self.assertLess(max(v[0] for v in r['good']['came_back'].values()), 1)


if __name__ == '__main__':
    unittest.main()
