"""Dense stereo depth (plan Step 7), from the C++ core (core/src/stereo.cpp; needs NVIDIA VPI, so the Jetson).

Depth is along the axis of the *rectified* left camera, in metres, 0 where it is not known, in a picture half the
camera's size.  T_rect_left turns left-camera points into that frame.
"""
import ctypes as C

import cv2
import numpy as np

from . import geom
from .core import _load

MATCH_PX = 0.25         # matching error the plan assumes, in pixels of the picture that is matched (the half-size one)


class _StereoOptions(C.Structure):
    _fields_ = [('diagonals', C.c_int32), ('min_support', C.c_int32), ('refine', C.c_int32),
                ('max_lr_px', C.c_double), ('max_depth_m', C.c_double)]


def half_K(P1):
    """Camera matrix of the half-size rectified picture."""
    f, cx, cy = P1[0][0], P1[0][2], P1[1][2]
    return np.array([[f / 2, 0, (cx - .5) / 2], [0, f / 2, (cy - .5) / 2], [0, 0, 1]])


def available():
    try:
        return hasattr(_load(), 'p6v_stereo_new')
    except OSError:
        return False


class StereoDepth:
    def __init__(self, cal, diagonals=False, max_lr_px=1.0, min_support=40, max_depth_m=10.0, refine=2):
        self._s = None
        self._lib = lib = _load()
        if not hasattr(lib, 'p6v_stereo_new'):
            raise RuntimeError('the C++ core was built without NVIDIA VPI: no stereo depth on this machine')
        dbl = C.POINTER(C.c_double)
        lib.p6v_stereo_new.restype = C.c_void_p
        lib.p6v_stereo_new.argtypes = [dbl] * 8 + [C.c_int32, C.c_int32, C.POINTER(_StereoOptions)]
        lib.p6v_stereo_free.restype = None
        lib.p6v_stereo_free.argtypes = [C.c_void_p]
        lib.p6v_stereo_run.argtypes = [C.c_void_p] * 5
        r, (w, h) = cal['rectification'], cal['image_size']
        a = [np.ascontiguousarray(x, dtype=float).ravel() for x in
             (cal['left']['K'], np.ravel(cal['left']['dist'])[:5], r['R1'], r['P1'],
              cal['right']['K'], np.ravel(cal['right']['dist'])[:5], r['R2'], r['P2'])]
        opt = _StereoOptions(diagonals, min_support, refine, max_lr_px, max_depth_m)
        self._s = lib.p6v_stereo_new(*[x.ctypes.data_as(dbl) for x in a], w, h, C.byref(opt))
        if not self._s:
            raise RuntimeError('stereo depth could not be set up')
        self.full, self.size = (w, h), (w // 2, h // 2)
        self.K = half_K(r['P1'])
        self.fb = -r['P2'][0][3] / 2                    # px m
        self.T_rect_left = geom.make_T(np.array(r['R1'], float))

    def __del__(self):
        if getattr(self, '_s', None):
            self._lib.p6v_stereo_free(self._s)
            self._s = None

    def run(self, left, right):
        """(depth (h/2, w/2) float32 m, rectified left picture)"""
        left, right = np.ascontiguousarray(left), np.ascontiguousarray(right)
        for x in (left, right):
            if x.dtype != np.uint8 or x.shape != self.full[::-1]:
                raise ValueError('two 8-bit grey pictures of the calibrated size are needed')
        z = np.empty(self.size[::-1], np.float32)
        grey = np.empty(self.size[::-1], np.uint8)
        rc = self._lib.p6v_stereo_run(self._s, left.ctypes.data, right.ctypes.data, z.ctypes.data, grey.ctypes.data)
        if rc:
            raise RuntimeError(f'stereo depth failed ({rc})')
        return z, grey

    def predicted_error(self, z, match_px=MATCH_PX):
        """1-sigma depth error (m) at depth z for a matching error in half-size pixels: z^2 / (f b) * error."""
        return np.asarray(z, float) ** 2 / self.fb * match_px

    def points(self, z, mask=None):
        """(N,3) points in the rectified left frame."""
        ok = z > 0 if mask is None else (z > 0) & mask
        v, u = np.nonzero(ok)
        d = z[ok].astype(float)
        return np.c_[(u - self.K[0, 2]) / self.K[0, 0] * d, (v - self.K[1, 2]) / self.K[1, 1] * d, d]


def colors(z, near=.3):
    """Depth as a picture: red near, blue far, black unknown."""
    v = cv2.applyColorMap(np.clip(255 * near / np.maximum(z, near), 0, 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    v[z <= 0] = 0
    return v


def board_plane(cal, spec, det_l, det_r, min_corners=6):
    """Where a calibration board really is, from its printed corners (ids, pixels) seen by both eyes: T_left_board of
    the board's known corner grid fitted to the triangulated corners, its misfit (m rms), and the distance of the
    board's middle from the left eye alone (uses the printed size instead of the camera spacing).  None if too few."""
    (il, pl), (ir, pr) = det_l, det_r
    ids = np.intersect1d(il, ir)
    X = spec.corners_m()[ids]
    if len(ids) < min_corners or np.linalg.svd(X - X.mean(0))[1][1] < .5 * spec.square_m:
        return None
    xl, xr = [p[np.searchsorted(i, ids)] for i, p in ((il, pl), (ir, pr))]          # ids come sorted
    Kl, dl, Kr, dr = [np.array(cal[e][k], float) for e in ('left', 'right') for k in ('K', 'dist')]
    P = geom.triangulate(np.eye(4)[:3], np.array(cal['T_right_left'], float)[:3],
                         geom.undistort_pixels(Kl, dl, xl), geom.undistort_pixels(Kr, dr, xr))
    ca, cb = X.mean(0), P.mean(0)
    U, _, Vt = np.linalg.svd((X - ca).T @ (P - cb))
    R = Vt.T @ np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))]) @ U.T
    T = geom.make_T(R, cb - R @ ca)
    ok, rv, tv = cv2.solvePnP(X, xl, Kl, dl, flags=cv2.SOLVEPNP_IPPE)
    one_eye = geom.from_rvec(rv, tv)
    mid = np.r_[ca, 1]
    return T, float(np.sqrt(np.mean(np.sum((geom.apply(T, X) - P) ** 2, 1)))), float((one_eye @ mid)[2] - (T @ mid)[2])


def board_check(sd, spec, T_left_board, z, inset=.004):
    """Depth picture against the board's true plane, over the board's face: dict of distance (m), known share,
    bias / rms (m) and the same in matching pixels, share of wrong matches (over 2 px off).  None if out of view."""
    T = sd.T_rect_left @ T_left_board
    w, h = spec.size_m()
    c = geom.apply(T, [[inset, inset, 0], [w - inset, inset, 0], [w - inset, h - inset, 0], [inset, h - inset, 0]])
    px = c @ sd.K.T
    px = px[:, :2] / px[:, 2:]
    if c[:, 2].min() < .05 or px.min() < 0 or (px >= np.array(sd.size) - 1).any():
        return None
    mask = np.zeros(z.shape, np.uint8)
    cv2.fillConvexPoly(mask, np.round(px).astype(np.int32), 1)
    v, u = np.nonzero(mask)
    ray = np.c_[(u - sd.K[0, 2]) / sd.K[0, 0], (v - sd.K[1, 2]) / sd.K[1, 1], np.ones(len(u))]
    n = T[:3, 2]
    true, got = (n @ T[:3, 3]) / (ray @ n), z[v, u]
    both = u > sd.fb / true + 5                                 # the rest is outside the right eye's picture
    u, v, true, got = u[both], v[both], true[both], got[both]
    known = got > 0
    if known.sum() < 50:
        return None
    e = (got - true)[known]
    e_px = e / sd.predicted_error(true[known], 1.0)
    good = np.abs(e_px) < 2
    rms = lambda x: float(np.sqrt(np.mean(x[good] ** 2)))
    return dict(distance_m=float(np.median(true)), known=float(known.mean()), bias_m=float(np.median(e)), rms_m=rms(e),
                bias_px=float(np.median(e_px)), rms_px=rms(e_px), wrong=float(1 - good.mean()),
                predicted_m=float(sd.predicted_error(np.median(true))),
                tilt_deg=float(np.degrees(np.arccos(abs(n[2])))), outline=px.tolist())


def fit_plane(P, keep=3.0, rounds=10):
    """(unit normal n, offset c) with n.p = c, least squares, points beyond keep robust sigmas left out in turn;
    n points at the camera side (c < 0)."""
    use = np.ones(len(P), bool)
    for _ in range(rounds):
        m = P[use].mean(0)
        n = np.linalg.svd(P[use] - m, full_matrices=False)[2][2]
        e = (P - m) @ n
        s = 1.4826 * np.median(np.abs(e[use])) + 1e-9
        new = np.abs(e) < keep * s
        if (new == use).all():
            break
        use = new
    c = float(n @ m)
    return (n, c) if c < 0 else (-n, -c)
