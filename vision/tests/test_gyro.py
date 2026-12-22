"""Gyro helper: integration, bias learning, and a VO turn too fast for the plain prediction."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from p6v import geom  # noqa: E402
from p6v.gyro import GyroAid, exp, log  # noqa: E402

R_CI = geom.rot_xyz(.3, -1.1, .7)


def readings(bias, T=20., hz=200):
    t = np.arange(0, T, 1 / hz)
    w = np.column_stack([np.sin(t), .5 * np.cos(2 * t), .3 * np.sin(.7 * t)])
    return t, w, w + bias


class Gyro(unittest.TestCase):
    def test_turn_matches_fine_integration(self):
        t, w, _ = readings(0)
        g = GyroAid(R_CI)
        g.add(t, w)
        got = g.turn(1.003, 1.053)
        R = np.eye(3)
        for a in 1.003 + 1e-4 * np.arange(500):
            m = a + .5e-4
            R = R @ exp(np.array([np.sin(m), .5 * np.cos(2 * m), .3 * np.sin(.7 * m)]) * 1e-4)
        self.assertLess(np.degrees(geom.rotation_angle(got.T @ (R_CI @ R @ R_CI.T))), 1e-3)

    def test_learns_the_bias_from_the_vo(self):
        b = np.array([.02, -.03, .08])
        t, w, wb = readings(b)
        g, true = GyroAid(R_CI), GyroAid(R_CI)
        g.add(t, wb)
        true.add(t, w)
        for k in range(1, 390):
            a, c = .05 * (k - 1), .05 * k
            g.learn(g.turn(a, c), true.turn(a, c), .05)
        self.assertLess(np.abs(g.bias - b).max(), .004)

    def test_no_answer_without_readings(self):
        g = GyroAid(np.eye(3))
        self.assertIsNone(g.turn(0, .05))
        g.add([0, .01, .2], np.zeros((3, 3)))
        self.assertIsNone(g.turn(0, .15))                              # hole
        self.assertIsNone(g.turn(.1, .3))                              # not yet read

    def test_log_exp(self):
        np.testing.assert_allclose(log(exp([.1, -.2, .3])), [.1, -.2, .3], atol=1e-9)


if __name__ == '__main__':
    unittest.main()
