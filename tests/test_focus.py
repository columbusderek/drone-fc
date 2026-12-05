import unittest

import cv2
import numpy as np

from p6v.focus import PeakTracker, centre_roi, compose, focus_score, saturation


def checker(h=800, w=1280, sq=20):
    y, x = np.mgrid[0:h, 0:w]
    return (((x // sq + y // sq) % 2) * 200 + 25).astype(np.uint8)


class FocusTest(unittest.TestCase):
    def test_score_falls_with_blur(self):
        img = checker()
        scores = [focus_score(cv2.GaussianBlur(img, (0, 0), s) if s else img) for s in (0, 0.8, 1.6, 3.2)]
        self.assertTrue(all(a > b for a, b in zip(scores, scores[1:])), scores)

    def test_score_uses_centre_only(self):
        img = np.full((400, 600), 128, np.uint8)
        img[:, :50] = checker(400, 50)          # detail only at the edge, outside a 33 % centre box
        self.assertAlmostEqual(focus_score(img, 0.33), 0.0)
        self.assertGreater(focus_score(img, 1.0), 0.0)

    def test_roi_is_centred(self):
        x0, y0, x1, y1 = centre_roi((800, 1280), 0.5)
        self.assertEqual((x0, y0, x1, y1), (320, 200, 960, 600))

    def test_peak_tracker(self):
        t = PeakTracker(alpha=1.0)
        for v in (10, 30, 20):
            t.update(v)
        self.assertEqual(t.peak, 30)
        self.assertAlmostEqual(t.fraction(), 20 / 30)
        t.reset()
        self.assertEqual(t.peak, 20)
        self.assertAlmostEqual(t.fraction(), 1.0)

    def test_saturation(self):
        img = np.zeros((10, 10), np.uint8)
        img[0, :5] = 255
        self.assertAlmostEqual(saturation(img), 0.05)

    def test_compose_shape(self):
        img = checker()
        st = {e: {'score': 1.0, 'peak': 2.0, 'frac': 0.5, 'sat': 0.0} for e in 'LR'}
        out = compose(img, img, st, view_w=640, crop=(640, 320))
        self.assertEqual(out.shape, (400 + 44 + 320, 2 * 640 + 4, 3))


if __name__ == '__main__':
    unittest.main()
