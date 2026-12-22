"""The C++ core against the Python tracker (plan Step 6).  Skipped where the core is not built.
Saved pictures: tools/compare_core.py."""
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import cv2
import numpy as np

from p6v import core, geom
from p6v.track import CubeTracker, _outward
from test_track import S, cube_pose, real_rig


def picture(shift=(0, 0), ids=((1, 400), (0, 800))):
    """Separate drawn markers on grey, moved by shift."""
    img = np.full((800, 1280), 128, np.uint8)
    for mid, x in ids:
        m = cv2.copyMakeBorder(cv2.aruco.generateImageMarker(S.dictionary_obj(), mid, 200), 50, 50, 50, 50,
                               cv2.BORDER_CONSTANT, value=255)
        c = np.float32([[0, 0], [76, 9], [71, 88], [-6, 77]]) + np.float32([x, 300]) + np.float32(shift)
        H = cv2.getPerspectiveTransform(np.float32([[50, 50], [250, 50], [250, 250], [50, 250]]), c)
        w = cv2.warpPerspective(m, H, (1280, 800), borderValue=0)
        mask = cv2.warpPerspective(np.full_like(m, 255), H, (1280, 800), flags=cv2.INTER_NEAREST)
        img[mask > 0] = w[mask > 0]
    return img


@unittest.skipIf(core.library_path() is None, 'C++ core not built')
class Core(unittest.TestCase):
    def same(self, a, b, tol=1e-6):
        for x, y in zip(a, b):
            self.assertEqual(set(x), set(y))
            for i in x:
                self.assertLess(np.abs(np.asarray(x[i]) - y[i]).max(), tol)

    def test_same_pose(self):
        rig, rng = real_rig(), np.random.default_rng(5)
        py, cc = CubeTracker(S, rig), core.CoreTracker(S, rig)
        n = 0
        for k in range(60):
            T = cube_pose(rng.uniform(.35, .8), *rng.uniform(-60, 60, 3))
            dets = []
            for Tc, K, dist in ((T, rig.K_l, rig.d_l), (rig.T_rl @ T, rig.K_r, rig.d_r)):
                d = {}
                for i, c in S.corners().items():
                    cen = geom.apply(Tc, c).mean(0)
                    if -(Tc[:3, :3] @ _outward(c)) @ cen / np.linalg.norm(cen) > .1:
                        d[i] = geom.project(K, dist, Tc, c) + rng.normal(0, .3, (4, 2))
                dets.append(d)
            if k % 10 == 9:
                dets[1] = {}                                    # one eye only
            p, c = py.estimate(None, None, dets=dets), cc.estimate(None, None, dets=dets)
            self.assertEqual((p.ok, p.ids_l, p.ids_r, p.method, p.reason), (c.ok, c.ids_l, c.ids_r, c.method, c.reason))
            if p.ok:
                n += 1
                self.assertLess(np.linalg.norm(p.T_left_target[:3, 3] - c.T_left_target[:3, 3]), 1e-8)
                self.assertAlmostEqual(p.rms_px, c.rms_px, 6)
        self.assertGreater(n, 40)

    def test_same_markers(self):
        rig = real_rig()
        L, R = picture(), picture((-120, 3))
        self.same(CubeTracker(S, rig).detect_pair(L, R), core.CoreTracker(S, rig).detect_pair(L, R))

    def test_live_search_follows_and_recovers(self):
        cc = core.CoreTracker(S, real_rig(), full_every=4)
        full = lambda img: cc.detect_pair(img, img)
        for k in range(12):                                     # 15 px per frame
            img = picture((15 * k, 5 * k))
            self.same(cc.detect_next(img, img), full(img))
        img = picture((-250, 150))                              # far jump: lost, found again in the same frame
        self.same(cc.detect_next(img, img), full(img))
        more = picture((-250, 150), ids=((1, 400), (0, 800), (2, 1100)))
        for _ in range(200):                                    # a new marker comes from the background search
            d = cc.detect_next(more, more)
            if len(d[0]) == len(d[1]) == 3:
                break
            time.sleep(.01)
        self.same(d, full(more))
        blank = np.full((800, 1280), 100, np.uint8)
        self.assertEqual(cc.detect_next(blank, blank), ({}, {}))
        self.same(cc.detect_next(img, img), full(img))

    def test_no_markers(self):
        blank = np.full((800, 1280), 100, np.uint8)
        p = core.CoreTracker(S, real_rig()).estimate(blank, blank)
        self.assertFalse(p.ok)
        self.assertEqual(p.reason, 'no cube markers')


if __name__ == '__main__':
    unittest.main()
