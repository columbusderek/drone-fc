"""VO's point rules: look-alike stereo matches are refused, and few but agreeing points still give a pose."""
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from p6v import geom
from p6v.vo import Settings, StereoVO
from tests.test_vo import Plane, look_down

K = np.array([[467.5, 0, 319.5], [0, 467.5, 199.5], [0, 0, 1.]])


class Support(unittest.TestCase):
    def setUp(self):
        rng = np.random.default_rng(0)
        self.pts = np.column_stack([rng.uniform(300, 630, 120), rng.uniform(10, 390, 120)])
        self.d = 280 + .1 * (self.pts[:, 0] - 450)              # a tilted bench about 0.25 m away

    def test_look_alike_matches_dropped(self):
        d = self.d.copy()
        bad = np.arange(0, 120, 8)
        d[bad] = np.linspace(40, 200, len(bad))                 # the wrong key: up to 1.8 m
        ok = StereoVO(K, .15, Settings(support_min=4)).supported(self.pts, d, self.pts, d)
        self.assertFalse(ok[bad].any())
        self.assertGreater(np.delete(ok, bad).mean(), .95)

    def test_off(self):
        vo = StereoVO(K, .15, Settings(support_min=0))
        self.assertTrue(vo.supported(self.pts, self.d, self.pts, self.d).all())


class NearPoints(unittest.TestCase):
    def match(self, height, **kw):
        plane, rng = Plane(), np.random.default_rng(1)
        T = look_down(0, 0, height)
        L, R = plane.view(T, rng), plane.view(T @ geom.make_T(np.eye(3), [.15, 0, 0]), rng)
        vo = StereoVO(K, .15, Settings(**kw))
        d = vo.match_right(L, R, vo.corners(L))
        return int(np.isfinite(d).sum()), vo.too_close

    def test_near_bench_is_too_close_not_far(self):
        kept, near = self.match(.3)
        self.assertGreater(near, 100)
        self.assertLess(kept, .02 * near)

    def test_bench_beyond_the_limit_is_kept(self):
        kept, near = self.match(.6)
        self.assertGreater(kept, 100)
        self.assertLess(near, .02 * kept)

    def test_no_limit(self):
        kept, near = self.match(.3, min_depth_m=0)
        self.assertGreater(kept, 100)
        self.assertEqual(near, 0)


class FewPoints(unittest.TestCase):
    def solve(self, n_good, n_bad, **kw):
        rng = np.random.default_rng(3)
        n = n_good + n_bad
        P = np.column_stack([rng.uniform(-.15, .15, n), rng.uniform(-.1, .1, n), rng.uniform(.3, .5, n)])
        T = geom.make_T(geom.rot_xyz(.03, -.02, .05), [.01, -.005, .01])
        c = (T[:3, :3] @ P.T).T + T[:3, 3]
        uv = (K @ c.T).T[:, :2] / c[:, 2:] + rng.normal(0, .1, (n, 2))
        uv[n_good:] += rng.uniform(20, 60, (n_bad, 2)) * rng.choice([-1, 1], (n_bad, 2))
        got, fit = StereoVO(K, .15, Settings(**kw)).pose(P, uv, np.eye(4))
        return T, got, fit

    def test_few_agreeing_points_give_a_pose(self):
        T, got, fit = self.solve(25, 3)
        self.assertIsNotNone(got)
        self.assertLess(np.linalg.norm(got[:3, 3] - T[:3, 3]), .002)
        self.assertFalse(fit[25:].any())

    def test_few_disagreeing_points_do_not(self):
        self.assertIsNone(self.solve(20, 20)[1])

    def test_too_few_points_do_not(self):
        self.assertIsNone(self.solve(12, 0)[1])

    def test_old_rule_when_off(self):
        self.assertIsNone(self.solve(25, 3, low_inliers=40)[1])


class Coast(unittest.TestCase):
    def lose(self, n, **kw):
        """n frames whose pose fails, after steady motion of 10 mm per frame along x."""
        vo = StereoVO(K, .15, Settings(**kw))
        blank = np.zeros((400, 640), np.uint8)
        vo.process(blank, blank)
        vo.vel = geom.make_T(np.eye(3), [.01, 0, 0])
        return [vo.process(blank, blank) for _ in range(n)]

    def test_carries_the_last_motion_on_then_stops(self):
        f = self.lose(8, coast=5)
        self.assertFalse(any(x.ok for x in f))
        np.testing.assert_allclose([x.T_world_cam[0, 3] for x in f], [.01, .02, .03, .04, .05, .05, .05, .05], atol=1e-9)

    def test_off_stands_still(self):
        self.assertEqual(self.lose(3, coast=0)[-1].T_world_cam[0, 3], 0)


if __name__ == '__main__':
    unittest.main()
