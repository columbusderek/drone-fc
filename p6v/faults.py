"""Made-up trouble for testing: spoils rectified stereo pairs during a given stretch of a recording."""
import cv2
import numpy as np


class Fault:
    """spec 'kind:share:t0:t1' (seconds). kinds: cover (plain grey patch over the left `share` of the view), poster (a
    textured sheet there, 1.3 m away, going along with the camera and sliding .3 m/s), black (dark, nearly no picture)."""

    def __init__(self, spec, f, b, size, seed=0):
        kind, share, t0, t1 = spec.split(':')
        self.kind, self.t0, self.t1, (self.w, self.h) = kind, float(t0), float(t1), size
        if kind not in ('cover', 'poster', 'black'):
            raise ValueError(kind)
        self.n, self.f, self.d = int(self.w * float(share)), f, f * b / 1.3
        self.rng = np.random.default_rng(seed)
        x = sum(cv2.resize(self.rng.normal(0, 1, (self.h // k + 1, 4 * self.w // k)).astype(np.float32), (4 * self.w, self.h),
                           interpolation=cv2.INTER_CUBIC) for k in (6, 14, 40))
        self.sheet = np.clip(110 + 30 * x, 0, 255).astype(np.uint8)

    def on(self, t):
        return self.t0 <= t < self.t1

    def __call__(self, t, L, R):
        if not self.on(t):
            return L, R
        if self.kind == 'black':
            return tuple(np.clip(self.rng.normal(17, 1.5, i.shape), 0, 255).astype(np.uint8) for i in (L, R))
        L, R = L.copy(), R.copy()
        e = max(0, int(round(self.n - self.d)))                        # the sheet's edge as the right eye sees it
        if self.kind == 'cover':
            L[:, :self.n], R[:, :e] = 110, 110
            return L, R
        s = self.w + (t - self.t0) * .3 * self.f / 1.3 % (2 * self.w)
        cut = lambda x, n: cv2.warpAffine(self.sheet, np.float32([[1, 0, x], [0, 1, 0]]), (max(n, 1), self.h),
                                          flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP)
        L[:, :self.n] = cut(s, self.n)
        if e:
            R[:, :e] = cut(s + self.d, e)
        return L, R
