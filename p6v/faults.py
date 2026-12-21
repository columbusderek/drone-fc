"""Made-up trouble for testing: spoils rectified stereo pairs during a given stretch of a recording."""
import cv2
import numpy as np


class Fault:
    """spec 'kind:share:t0:t1' (seconds). kinds: cover (plain grey patch over the left `share` of the view), poster (a
    textured sheet there, 1.3 m away, going along with the camera and sliding .3 m/s), black (dark, nearly no picture);
    in the world, set up anew 2 m in front of the camera every 2 s: sway (a sheet going 5 cm to and fro once a second, like
    a branch), walk (.5 m/s sideways). These two need the true path: where(t) -> world <- rectified left camera."""

    def __init__(self, spec, f, b, size, seed=0, K=None, where=None):
        kind, share, t0, t1 = spec.split(':')
        self.kind, self.t0, self.t1, (self.w, self.h) = kind, float(t0), float(t1), size
        if kind not in ('cover', 'poster', 'black', 'sway', 'walk'):
            raise ValueError(kind)
        self.K, self.b, self.where, self.set_up, self.share = K, b, where, None, float(share)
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
        if self.kind in ('sway', 'walk'):
            return self.in_world(t, L, R)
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

    def in_world(self, t, L, R):
        T = self.where(t)
        k = int((t - self.t0) // 2)
        if self.set_up is None or self.set_up[0] != k:
            self.set_up = (k, t, T)
        _, t0, T0 = self.set_up
        go = .05 * np.sin(2 * np.pi * (t - t0)) if self.kind == 'sway' else .5 * (t - t0)
        z, wide = 2., self.share * self.w / self.f * 2.
        left = -self.K[0, 2] / self.f * z + go                        # sheet corner, metres in the camera of T0
        px = wide / (self.share * self.w)                             # metres per sheet pixel: 1:1 when set up
        P = np.array([[px, 0, left], [0, px, -self.K[1, 2] / self.f * z - .5 * self.h * px], [0, 0, z]])      # sheet (u, v, 1) -> T0
        D = np.linalg.inv(T) @ T0
        out, sheet = [], self.sheet[:, :self.n]
        sheet = np.vstack([sheet, sheet[::-1]])                       # twice as high as the view
        for img, x in ((L, 0.), (R, self.b)):
            H = self.K @ (D[:3, :3] @ P + np.outer(D[:3, 3] - [x, 0, 0], [0, 0, 1]))
            if min((H @ [u, v, 1])[2] for u in (0, self.n) for v in (0, 2 * self.h)) < .2:
                return L, R                                           # flown past it
            m = cv2.warpPerspective(np.full(sheet.shape, 255, np.uint8), H, (self.w, self.h), flags=cv2.INTER_NEAREST)
            out.append(np.where(m > 0, cv2.warpPerspective(sheet, H, (self.w, self.h)), img))
        return tuple(out)
