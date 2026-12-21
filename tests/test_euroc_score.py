"""The EuRoC scorer on made-up paths: no pictures needed."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parents[1] / 'tools')]
import euroc_score as E  # noqa: E402
from p6v import geom  # noqa: E402


class Score(unittest.TestCase):
    def setUp(self):
        self.gt_t = np.arange(0, 60, .005)
        s = self.gt_t / 6
        self.G = np.array([geom.make_T(geom.rot_xyz(.2 * np.sin(a), .1 * a, 0), [3 * np.sin(a), a, np.cos(2 * a)]) for a in s])
        self.t, self.T = self.gt_t[::10], self.G[::10]

    def test_other_start_frame_costs_nothing(self):
        W = geom.make_T(geom.rot_xyz(.3, -1., 2.), [5, 6, 7])
        r = E.score(self.t, np.array([W @ T for T in self.T]), self.gt_t, self.G)
        self.assertLess(r['ate_m'], 1e-6)
        self.assertLess(r['drift_pct'], 1e-4)

    def test_scale_error_is_not_hidden(self):
        T = self.T.copy()
        T[:, :3, 3] *= 1.05
        r = E.score(self.t, T, self.gt_t, self.G)
        p = self.T[:, :3, 3] - self.T[:, :3, 3].mean(0)
        self.assertAlmostEqual(r['ate_m'], .05 * np.sqrt((p ** 2).sum(1).mean()), places=3)

    def test_pictures_outside_the_truth_are_left_out(self):
        r = E.score(np.r_[self.t, 100.], np.concatenate([self.T, [geom.make_T(np.eye(3), [1e3, 0, 0])]]), self.gt_t, self.G)
        self.assertEqual(r['frames'], len(self.t))
        self.assertLess(r['ate_m'], 1e-6)

    def test_brightness_jump_is_evened_out(self):
        img = np.random.default_rng(0).integers(60, 110, (480, 752)).astype(np.uint8)
        lv = E.Leveler()
        lv(img, img)
        out, _ = lv((img * 1.5).astype(np.uint8), img)
        self.assertLess(abs(out.mean() - img.mean()), 2)

    def test_quaternion(self):
        np.testing.assert_allclose(E.quat_R(np.cos(.2), 0, 0, np.sin(.2)), geom.rot_xyz(0, 0, .4), atol=1e-12)


if __name__ == '__main__':
    unittest.main()
