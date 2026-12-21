"""The joint camera + IMU adjustment on a made-up flight: known path, points, speeds, gravity and IMU offsets."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path[:0] = [str(Path(__file__).resolve().parents[1]), str(Path(__file__).resolve().parent)]
from p6v import geom, imu, vio  # noqa: E402
from test_imu import G, pose, reading, vel  # noqa: E402

K, B = np.array([[450., 0, 376], [0, 450, 240], [0, 0, 1]]), .11
T_CI = geom.make_T(geom.rot_xyz(.02, -.03, 1.55), [.06, -.02, .01])
BG, BA = np.array([.02, -.03, .05]), np.array([.08, -.05, .1])


def scene(m=10, step=.3, px=.3, seed=0, t0=1.0):
    """Keyframes, sightings and IMU links of a flight; returns the truth and noisy measurements."""
    rng, t = np.random.default_rng(seed), t0 + step * np.arange(m)
    q = imu.Noise()
    Twb = [geom.make_T(*pose(x)) for x in t]
    T = np.array([T_CI @ geom.inv(x) for x in Twb])
    X, kf, lm, uv, ur = [], [], [], [], []
    for i in range(m):                                                 # points seen from each keyframe, followed for four
        for _ in range(25):
            z = rng.uniform(1.5, 8)
            c = np.array([(rng.uniform(80, 700) - 376) / 450 * z, (rng.uniform(20, 460) - 240) / 450 * z, z])
            X.append(geom.apply(geom.inv(T[i]), c)[0])
            for j in range(i, min(m, i + 4)):
                y = geom.apply(T[j], X[-1])[0]
                if y[2] < .3:
                    continue
                u, v = 450 * y[0] / y[2] + 376, 450 * y[1] / y[2] + 240
                if 0 < u < 752 and 0 < v < 480:
                    kf.append(j); lm.append(len(X) - 1); uv.append([u, v] + rng.normal(0, px, 2))
                    ur.append(u - 450 * B / y[2] + rng.normal(0, px))
    links = []
    for a, b in zip(t[:-1], t[1:]):
        x = np.linspace(a, b, int(round((b - a) * 200)) + 1)
        r = np.array([np.r_[reading(y, BG, BA)] for y in x]).reshape(-1, 6)
        links.append((x, r[:, :3] + rng.normal(0, q.gyro / 3 * 200 ** .5, (len(x), 3)),
                      r[:, 3:] + rng.normal(0, q.accel / 3 * 200 ** .5, (len(x), 3))))
    return t, T, np.array(X), np.array(kf), np.array(lm), np.array(uv), np.array(ur), links


class Vio(unittest.TestCase):
    def test_finds_speed_gravity_and_offsets(self):
        t, T, X, kf, lm, uv, ur, links = scene()
        V = np.array([vel(x) for x in t])
        rng = np.random.default_rng(3)
        T1 = np.array([T[0]] + [vio.ba.exp_left(np.r_[rng.normal(0, .003, 3), rng.normal(0, .01, 3)]) @ x for x in T[1:]])
        pre = [imu.Preint(*l, BG, np.zeros(3)) for l in links]
        V1, g1, ba1, _ = vio.start(T1, pre, T_CI)
        self.assertLess(np.abs(V1 - V).max(), .3)
        m, s = len(T), vio.VioSettings(v_sigma=1., ba_sigma=1.)
        st, X2, err, info = vio.vi_adjust(T1, V1, [BG + .001] * m, [ba1] * m, g1, X + rng.normal(0, .02, X.shape), kf, lm,
                                          uv, ur, K, B, pre, T_CI, s, iters=20, g_sigma=1.)
        T2, V2, Bg2, Ba2, g2 = st
        self.assertLess(np.linalg.norm(T2[:, :3, 3] - T[:, :3, 3], axis=1).max(), .015)
        self.assertLess(np.abs(V2 - V).max(), .04)
        self.assertLess(np.abs(Bg2 - BG).max(), .001)
        self.assertLess(np.degrees(np.arccos(g2 @ G / np.linalg.norm(g2) / np.linalg.norm(G))), .6)
        self.assertLess(info['imu_cost'], 1.5)

    def test_imu_carries_keyframes_that_see_nothing(self):
        t, T, X, kf, lm, uv, ur, links = scene(seed=1)
        m, see = len(T), (kf < 5) | (kf > 6)
        T1 = T.copy()
        T1[5, :3, 3] += .3
        T1[6, :3, 3] -= .3
        pre = [imu.Preint(*l, BG, BA) for l in links]
        st, *_ = vio.vi_adjust(T1, [vel(x) for x in t], [BG] * m, [BA] * m, G, X, kf[see], lm[see], uv[see], ur[see], K, B,
                               pre, T_CI, vio.VioSettings(), iters=20)
        place = lambda T: vio.body(T, T_CI)[1]
        self.assertLess(np.linalg.norm(place(st[0]) - place(T), axis=1).max(), .02)

    def test_turns_are_better_with_the_imu(self):
        with_imu, without = [], []
        for seed in range(4):
            t, T, X, kf, lm, uv, ur, links = scene(seed=seed, px=.6)
            m, pre = len(T), [imu.Preint(*l, BG, BA) for l in links]
            args = (kf, lm, uv, ur, K, B)
            st, *_ = vio.vi_adjust(T, [vel(x) for x in t], [BG] * m, [BA] * m, G, X, *args, pre, T_CI, vio.VioSettings())
            T0, *_ = vio.ba.bundle_adjust(T, X, *args)
            off = lambda A: geom.rotation_angle(A[-1, :3, :3] @ T[-1, :3, :3].T)
            with_imu.append(off(st[0])); without.append(off(T0))
        self.assertLess(np.mean(with_imu), .5 * np.mean(without), (np.degrees(with_imu), np.degrees(without)))

    def test_folding_the_oldest_keyframe_away_keeps_the_answer(self):
        """Fold keyframe 0 and the tracks that ended, solve the rest: the same states as solving everything."""
        t, T, X, kf, lm, uv, ur, links = scene(m=9, seed=2)
        m, args, s = len(T), (K, B), vio.VioSettings(v_sigma=.3, bg_sigma=.01, ba_sigma=.2)
        pre = [imu.Preint(*l, BG, BA) for l in links]
        V = np.array([vel(x) for x in t])
        ended = np.isin(lm, np.setdiff1d(lm[kf == 0], lm[kf == m - 1]))
        self.assertTrue(set(lm[kf == 0]) <= set(lm[ended]))            # so nothing of keyframe 0 is thrown away
        full, X2, _, info = vio.vi_adjust(T, V, [BG] * m, [BA] * m, G, X, kf, lm, uv, ur, *args, pre, T_CI, s, iters=30, leave=ended)
        rng, rest = np.random.default_rng(5), ~ended
        T1 = np.array([vio.ba.exp_left(np.r_[rng.normal(0, .001, 3), rng.normal(0, .005, 3)]) @ x for x in full[0][1:]])
        u, l2 = np.unique(lm[rest], return_inverse=True)
        part, *_ = vio.vi_adjust(T1, full[1][1:] + .01, full[2][1:], full[3][1:], full[4], X2[u], kf[rest] - 1, l2, uv[rest], ur[rest],
                                 *args, pre[1:], T_CI, s, iters=30, prior=info['prior'])
        self.assertLess(np.abs(part[0] - full[0][1:]).max(), 5e-4)
        self.assertLess(np.abs(part[1] - full[1][1:]).max(), 2e-3)
        self.assertLess(np.abs(part[3] - full[3][1:]).max(), 5e-3)

    def test_blind_spell_is_carried_by_the_imu(self):
        """No picture for 4 s: the pose follows the IMU, no empty keyframes, and what is known is kept."""
        v = vio.StereoVIO(K, B, T_CI)
        dark, t = np.full((480, 752), 17, np.uint8), np.arange(1, 5.0001, .005)
        r = [reading(x, BG, BA) for x in t]
        v.add_imu(t, np.array([x[0] for x in r]), np.array([x[1] for x in r]))
        v.process(dark, dark, 1.)
        v.T = geom.make_T(*pose(1.)) @ geom.inv(T_CI)
        v.v, v.g, v.bg, v.ba = vel(1.), G.copy(), BG.copy(), BA.copy()
        for x in np.arange(1.05, 4.9999, .05):
            f = v.process(dark, dark, float(x))
            self.assertFalse(f.ok)
        self.assertEqual(len(v.kfs), 1)
        self.assertIsNotNone(v.g)
        self.assertLess(np.linalg.norm((f.T_world_cam @ T_CI)[:3, 3] - pose(4.95)[1]), .01)

    def test_points_the_imu_contradicts_are_left_out(self):
        """60 still points and 140 that moved 5 cm together: the pose follows the few still ones, the rest is forgotten."""
        rng, v = np.random.default_rng(4), vio.StereoVIO(K, B, T_CI)
        z = rng.uniform(1.5, 5, 200)
        P = np.column_stack([(rng.uniform(60, 700, 200) - 376) / 450 * z, (rng.uniform(20, 460, 200) - 240) / 450 * z, z])
        q = P.copy()
        q[60:, 0] += .05
        uv = np.column_stack([450 * q[:, 0] / q[:, 2] + 376, 450 * q[:, 1] / q[:, 2] + 240]) + rng.normal(0, .2, (200, 2))
        v.g, v.now, v.X, v.tr_id, v.tr_uv = G, 1., P, np.arange(200), uv.astype(np.float32)
        Rb, p = vio.body(np.eye(4), T_CI)
        v.free, v.trust.sd_v = (Rb, p, np.zeros(3), .1), .01
        T, fit = v.pose(P, uv, np.eye(4))
        self.assertLess(np.linalg.norm(T[:3, 3]), .003)
        self.assertGreater(fit[:60].sum(), 55)
        self.assertEqual(fit[60:].sum(), 0)
        self.assertTrue(v.spent[60:].all() and not v.spent[:55].all())
        v.s.gate_px = 0.
        T, fit = v.pose(P, uv, np.eye(4))
        self.assertGreater(np.linalg.norm(T[:3, 3]), .03)              # without the IMU's word the majority wins

    def test_loose_imu_is_trusted_less(self):
        """loose_deg / loose_mm widen every link by a fixed amount, however short it is."""
        s = vio.VioSettings(loose_deg=.1, loose_mm=.2, accel_noise=.03)
        v = vio.StereoVIO(K, B, T_CI, s)
        self.assertAlmostEqual(v.s.noise.loose_rot, 2 ** .5 * np.radians(.1))
        self.assertAlmostEqual(v.s.noise.loose_p, 2 ** .5 * 2e-4)
        self.assertEqual(v.s.noise.accel, .03)
        self.assertEqual(vio.StereoVIO(K, B, T_CI).s.noise.loose_rot, 0)


if __name__ == '__main__':
    unittest.main()
