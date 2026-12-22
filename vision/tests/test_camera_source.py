import unittest

import numpy as np

from p6v.capture import CameraSource


class FakeCap:
    def __init__(self, frame):
        self.frame = frame

    def read(self):
        return True, self.frame.copy()

    def get(self, prop):
        return 0.0

    def release(self):
        pass


def source(frame, **kw):
    s = CameraSource.__new__(CameraSource)              # skip opening a real device
    s.layout, s.swap, s.rotate = 'side_by_side', kw.get('swap', False), kw.get('rotate', 0)
    s.caps = [FakeCap(frame)]
    return s


class CameraSourceTest(unittest.TestCase):
    def setUp(self):
        self.f = np.zeros((4, 8), np.uint8)
        self.f[0, 0] = 1        # top-left of the left half
        self.f[0, 4] = 2        # top-left of the right half

    def test_split(self):
        l, r, _ = source(self.f).read()
        self.assertEqual((l[0, 0], r[0, 0]), (1, 2))

    def test_rotate_keeps_halves(self):
        l, r, _ = source(self.f, rotate=180).read()
        self.assertEqual((l[-1, -1], r[-1, -1]), (1, 2))   # each eye turned, still on its own side
        self.assertEqual(l.shape, (4, 4))

    def test_rotate_then_swap(self):
        l, r, _ = source(self.f, rotate=180, swap=True).read()
        self.assertEqual((l[-1, -1], r[-1, -1]), (2, 1))


if __name__ == '__main__':
    unittest.main()
