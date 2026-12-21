"""IMU preintegration against a smooth made-up flight whose exact motion is known."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from p6v import geom, imu  # noqa: E402

G = np.array([.4, 9.7, 1.3])
G *= 9.81 / np.linalg.norm(G)


def pose(t):
    R = geom.rot_xyz(.3 * np.sin(1.3 * t), .5 * np.sin(.9 * t), .4 * np.cos(.7 * t))
    return R, np.array([1.5 * np.sin(.8 * t), .6 * np.cos(1.1 * t), .9 * np.sin(.5 * t)])


def vel(t, h=1e-4):
    return (pose(t + h)[1] - pose(t - h)[1]) / (2 * h)


def reading(t, bg=0., ba=0., h=1e-4):
    R = pose(t)[0]
    acc = (pose(t + h)[1] - 2 * pose(t)[1] + pose(t - h)[1]) / h ** 2
    return imu.log(pose(t - h)[0].T @ pose(t + h)[0]) / (2 * h) + bg, R.T @ (acc - G) + ba


def pre(a, b, bg=0., ba=0., use_bg=(0, 0, 0), use_ba=(0, 0, 0), hz=200):
    t = np.linspace(a, b, int(round((b - a) * hz)) + 1)
    r = [reading(x, bg, ba) for x in t]
    return imu.Preint(t, [x[0] for x in r], [x[1] for x in r], use_bg, use_ba)


class Imu(unittest.TestCase):
    def test_exp_log(self):
        v = np.random.default_rng(0).normal(0, 1, (50, 3))
        np.testing.assert_allclose(imu.log(imu.exp(v)), v, atol=1e-9)
        np.testing.assert_allclose(imu.log(imu.exp(v * 1e-6)), v * 1e-6, atol=1e-14)

    def test_predicts_the_next_state(self):
        p = pre(2., 2.5)
        R, x, v = p.predict(*pose(2.), vel(2.), G)
        self.assertLess(np.degrees(geom.rotation_angle(R.T @ pose(2.5)[0])), .002)
        self.assertLess(np.abs(x - pose(2.5)[1]).max(), 2e-5)
        self.assertLess(np.abs(v - vel(2.5)).max(), 1e-4)

    def test_offset_correction_without_integrating_again(self):
        def miss(k):
            bg, ba = k * np.array([.01, -.02, .015]), k * np.array([.1, -.05, .08])
            q, true = pre(2., 2.4, bg, ba), pre(2., 2.4, bg, ba, bg, ba)
            return np.array([np.linalg.norm(q.dp + q.Jpg @ bg + q.Jpa @ ba - true.dp),
                             np.linalg.norm(q.dv + q.Jvg @ bg + q.Jva @ ba - true.dv),
                             np.linalg.norm(imu.log(true.dR.T @ q.dR @ imu.exp(q.JRg @ bg)))])
        self.assertTrue((miss(1) < [1e-4, 1e-3, 1e-3]).all(), miss(1))
        self.assertTrue((miss(.2) < miss(1) / 12).all(), miss(.2) / miss(1))      # second order: 25 x smaller

    def test_residual_is_zero_at_the_truth_and_not_elsewhere(self):
        b = imu.Batch([pre(1., 1.3), pre(1.3, 1.6)])
        st = lambda t: (pose(t)[0], pose(t)[1], vel(t), np.zeros(3), np.zeros(3))
        A = [np.array(x) for x in zip(st(1.), st(1.3))]
        B = [np.array(x) for x in zip(st(1.3), st(1.6))]
        self.assertLess(np.abs(b.residual(np.arange(2), *A, *B, np.array([G, G]))).max(), .2)
        B[1] = B[1] + .01
        self.assertGreater(np.abs(b.residual(np.arange(2), *A, *B, np.array([G, G]))).max(), 5)

    def test_spread_matches_the_stated_uncertainty(self):
        rng, q, out = np.random.default_rng(1), imu.Noise(), []
        t = np.linspace(2, 2.3, 61)
        r = np.array([np.r_[reading(x)] for x in t]).reshape(-1, 6)
        ref = imu.Preint(t, r[:, :3], r[:, 3:], np.zeros(3), np.zeros(3))
        for _ in range(300):
            n = rng.normal(0, 1, r.shape) * np.r_[[q.gyro] * 3, [q.accel] * 3] * np.sqrt(200)
            p = imu.Preint(t, r[:, :3] + n[:, :3], r[:, 3:] + n[:, 3:], np.zeros(3), np.zeros(3))
            out.append(np.r_[imu.log(ref.dR.T @ p.dR), p.dv - ref.dv, p.dp - ref.dp])
        ratio = np.std(out, 0) / np.sqrt(np.diag(ref.P))
        self.assertTrue((ratio > .8).all() and (ratio < 1.2).all(), ratio)

    def test_loose_imu_reads_its_own_motion(self):
        """faults.ImuFault: integrating the shaken readings gives the path of an IMU swinging on the body."""
        from p6v.faults import ImuFault
        t = np.linspace(2, 2.5, 1001)
        r = np.array([np.r_[reading(x)] for x in t]).reshape(-1, 6)
        f = ImuFault('shake:.5:0:15')
        _, w, a = f.readings(t, r[:, :3], r[:, 3:])
        th = ImuFault('shake:.5:0:15').swing(t)[0]
        q = imu.Preint(t, w, a, np.zeros(3), np.zeros(3))
        R = pose(2.)[0] @ imu.exp(th[0]) @ q.dR
        self.assertLess(np.degrees(np.linalg.norm(imu.log(R.T @ pose(2.5)[0] @ imu.exp(th[-1])))), .01)
        self.assertLess(np.linalg.norm(pose(2.)[0] @ imu.exp(th[0]) @ q.dv + G * q.dt + vel(2.) - vel(2.5)), .002)
        self.assertAlmostEqual(ImuFault('time:5').readings(t, w, a)[0][0], 2.005)


if __name__ == '__main__':
    unittest.main()
