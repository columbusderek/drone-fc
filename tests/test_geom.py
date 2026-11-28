import sys, unittest
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
from p6v import geom


class Geom(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(0)
        self.K = np.array([[900., 0, 641], [0, 901, 399], [0, 0, 1]])
        self.D = np.array([-0.28, 0.09, 1e-4, -2e-4, -0.01])

    def test_inverse_and_composition(self):
        T = geom.make_T(geom.rot_xyz(.3, -.2, .1), [.1, -.2, .3])
        self.assertTrue(np.allclose(geom.inv(T) @ T, np.eye(4)))
        p = self.rng.normal(size=(5, 3))
        self.assertTrue(np.allclose(geom.apply(geom.inv(T), geom.apply(T, p)), p))
        r, t = geom.to_rvec(T)
        self.assertTrue(np.allclose(geom.from_rvec(r, t), T))

    def test_undistort_roundtrip(self):
        px = self.rng.uniform([0, 0], [1280, 800], (200, 2))
        n = geom.undistort_pixels(self.K, self.D, px)
        back = geom.project(self.K, self.D, np.eye(4), np.c_[n, np.ones(len(n))])
        self.assertLess(np.abs(back - px).max(), 1e-3)

    def test_triangulation_roundtrip(self):
        T_r_l = geom.make_T(geom.rot_xyz(.01, -.02, .005), [-.12, .001, 0])
        P1 = self.K @ np.eye(4)[:3]
        P2 = self.K @ T_r_l[:3]
        X = self.rng.uniform([-.3, -.2, .4], [.3, .2, 1.5], (50, 3))
        x1 = geom.project(self.K, np.zeros(5), np.eye(4), X)
        x2 = geom.project(self.K, np.zeros(5), T_r_l, X)
        self.assertLess(np.abs(geom.triangulate(P1, P2, x1, x2) - X).max(), 1e-9)


if __name__ == '__main__':
    unittest.main()
