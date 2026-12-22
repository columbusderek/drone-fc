"""Landmark memory on drawn pictures: a textured wall 3 m ahead, seen from known places."""
import sys
import unittest
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from p6v import geom  # noqa: E402
from p6v.memory import Memory  # noqa: E402

K, B, UP, Z = np.array([[400., 0, 320], [0, 400, 240], [0, 0, 1]]), .15, np.array([0., -1, 0]), 3.
rng = np.random.default_rng(1)
WALL = cv2.GaussianBlur(rng.integers(0, 255, (1200, 1600), np.uint8), (0, 0), 2)
WALL = cv2.normalize(WALL, None, 0, 255, cv2.NORM_MINMAX)


def seen(T, wall=WALL):
    """The wall (x -4..4 m, y -3..3 m at z = 3 m) from world <- camera T."""
    T_cw = geom.inv(T)
    to_wall = np.array([[.005, 0, -4], [0, .005, -3], [0, 0, 1.]])     # wall px -> x, y, 1
    H = K @ np.column_stack([T_cw[:3, 0], T_cw[:3, 1], T_cw[:3, 2] * Z + T_cw[:3, 3]]) @ to_wall
    return cv2.warpPerspective(wall, H, (640, 480))


def points(T, n=200):
    uv = np.column_stack([rng.uniform(30, 610, n), rng.uniform(30, 450, n)])
    d = np.column_stack([(uv[:, 0] - 320) / 400, (uv[:, 1] - 240) / 400, np.ones(n)]) @ T[:3, :3].T
    return uv, T[:3, 3] + d * ((Z - T[2, 3]) / d[:, 2])[:, None]


def pose(x=0., y=0., z=0., yaw=0.):
    return geom.make_T(geom.rot_xyz(0, np.radians(yaw), 0), [x, y, z])


class Remember(unittest.TestCase):
    def start(self, wall=WALL):
        m, T = Memory(K, B), pose()
        m.move(T, UP, .05)
        uv, X = points(T)
        self.assertTrue(m.store(seen(T, wall), T, uv, X, np.full(200, 5), m.n))
        return m

    def wander(self, m, T_end):
        """Look away for a while, then come back to T_end as the estimate has it."""
        for k in range(100):
            m.move(pose(.05 * k, yaw=min(90, 2 * k)), UP, .05)
        for k in range(100):
            m.move(pose(5 - .05 * k, yaw=max(0, 90 - 2 * k)), UP, .05)
        m.move(T_end, UP, .05)

    def test_drift_goes_when_the_place_is_seen_again(self):
        m, true = self.start(), pose(.3, .05, .2, 4)
        self.wander(m, pose(.36, .02, .17, 5))                         # 7 cm and 1 deg off
        before = np.trace(m.P)
        off = [np.linalg.norm(m.T[:3, 3] - true[:3, 3])]
        for _ in range(4):                                             # one look is believed only in part (floor_m)
            self.assertEqual(m.look(seen(true)), 1)
            off.append(np.linalg.norm(m.T[:3, 3] - true[:3, 3]))
        self.assertLess(off[1], .6 * off[0])
        self.assertLess(off[-1], .015)
        self.assertLess(np.degrees(geom.rotation_angle(m.T[:3, :3].T @ true[:3, :3])), .4)
        self.assertLess(np.trace(m.P), before)
        T = m.move(pose(.36, .02, .17, 5), UP, .05)                    # and the correction stays
        self.assertLess(np.linalg.norm(T[:3, 3] - true[:3, 3]), .015)

    def test_another_place_changes_nothing(self):
        m = self.start()
        self.wander(m, pose(.05))
        other = cv2.flip(WALL, 1)
        T, P = m.T.copy(), m.P.copy()
        self.assertEqual(m.look(seen(pose(), other)), 0)
        self.assertEqual(m.look(np.full((480, 640), 90, np.uint8)), 0)
        np.testing.assert_array_equal(m.T, T)
        np.testing.assert_array_equal(m.P, P)

    def test_never_surer_than_the_view(self):
        m = Memory(K, B)
        T = pose()
        m.move(T, UP, .05)
        m.P = np.diag([.2 ** 2] * 3 + [np.radians(1) ** 2])            # taken when unsure
        uv, X = points(T)
        m.store(seen(T), T, uv, X, np.full(200, 5), m.n)
        self.wander(m, T)
        for _ in range(10):
            m.look(seen(T))
        self.assertGreater(m.P[0, 0], .19 ** 2)

    def test_blind_flight_makes_it_unsure(self):
        m = self.start()
        for k in range(80):                                            # 4 s: really 0.15-0.8 m off on EuRoC
            m.move(pose(.01 * k), UP, .05, 'bad', False)
        dark = np.sqrt(np.trace(m.P[:3, :3]))
        self.assertTrue(.5 < dark < 1.2, dark)
        for k in range(20):                                            # sees again, still called bad: no longer growing
            m.move(pose(.8), UP, .05, 'bad', True)
        self.assertLess(np.sqrt(np.trace(m.P[:3, :3])), dark + .05)

    def test_looking_again_does_not_make_it_exact(self):
        """Looks from the same place share their errors: the claim stops falling well above a tenth of one look's."""
        m = self.start()
        self.wander(m, pose(.3))
        m.look(seen(pose(.3)))
        one = np.sqrt(np.trace(m.P[:3, :3]))
        for _ in range(50):
            m.look(seen(pose(.3)))
        self.assertGreater(np.sqrt(np.trace(m.P[:3, :3])), .5 * one)

    def test_a_look_that_disagrees_counts_for_less(self):
        m = self.start()
        self.wander(m, pose(.3))
        P0, T0 = m.P.copy(), m.last.copy()
        left = []
        for off in (0., .25):
            m.P, m.last, m.C = P0.copy(), T0 @ pose(off), np.eye(4)
            m.T = m.last.copy()
            if m.look(seen(pose(.3))):
                left.append(np.trace(m.P[:3, :3]))
        self.assertEqual(len(left), 2)
        self.assertGreater(left[1], left[0])

    def test_far_views_are_forgotten(self):
        m = self.start()
        T = pose(40.)
        m.move(T, UP, .05)
        uv, X = points(T)
        m.store(seen(pose()), T, uv, X, np.full(200, 5), m.n)
        self.assertEqual(len(m.views), 1)


if __name__ == '__main__':
    unittest.main()
