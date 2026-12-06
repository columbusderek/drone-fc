"""Mode A tracking (plan Step 4): pose of the marker cube from the calibrated stereo head.

Per frame pair:
  1. detect the cube's ArUco markers in each eye (ids seen twice in one image are dropped);
  2. initial pose: triangulate the corners of markers seen by both eyes and fit the cube model to
     them (Kabsch); with no common marker, PnP in the eye that sees most;
  3. refine: Levenberg-Marquardt on the reprojection error of every corner seen in either eye,
     through the full lens model of both cameras.
Result: T_left_target (cube frame -> left camera frame), the per-corner residual, and how many
markers each eye used.  Units: metres internally, mm / deg only in text.
"""
from dataclasses import dataclass, field

import cv2
import numpy as np

from . import geom
from .cube import detect


@dataclass
class StereoRig:
    K_l: np.ndarray
    d_l: np.ndarray
    K_r: np.ndarray
    d_r: np.ndarray
    T_rl: np.ndarray            # left camera -> right camera
    size: tuple = (1280, 800)

    @classmethod
    def from_calibration(cls, cal):
        a = lambda x: np.asarray(x, float)
        return cls(a(cal['left']['K']), a(cal['left']['dist']), a(cal['right']['K']), a(cal['right']['dist']),
                   a(cal['T_right_left']), tuple(cal.get('image_size', (1280, 800))))


@dataclass
class CubePose:
    ok: bool
    T_left_target: np.ndarray = None
    rms_px: float = float('nan')            # reprojection RMS over all corners used
    max_px: float = float('nan')
    ids_l: list = field(default_factory=list)
    ids_r: list = field(default_factory=list)
    n_corners: int = 0
    method: str = ''
    reason: str = ''

    def position_mm(self):
        return self.T_left_target[:3, 3] * 1000

    def summary(self):
        if not self.ok:
            return f'no pose ({self.reason})'
        x, y, z = self.position_mm()
        rv, _ = geom.to_rvec(self.T_left_target)
        return (f'xyz {x:8.2f} {y:8.2f} {z:8.2f} mm  rot {np.degrees(np.linalg.norm(rv)):6.2f} deg  '
                f'rms {self.rms_px:.3f} px  markers L{self.ids_l} R{self.ids_r}')


def _outward(c):
    """Unit outward normal of a marker from its corners (TL, TR, BR, BL seen from outside)."""
    n = np.cross(c[3] - c[0], c[1] - c[0])
    return n / np.linalg.norm(n)


def _kabsch(A, B):
    """T with B ~ T @ A (rigid, least squares)."""
    ca, cb = A.mean(0), B.mean(0)
    U, _, Vt = np.linalg.svd((A - ca).T @ (B - cb))
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return geom.make_T(R, cb - R @ ca)


class CubeTracker:
    def __init__(self, spec, rig, min_view_cos=0.15):
        self.spec, self.rig = spec, rig
        self.model = spec.corners()                     # {id: (4,3)} in the cube frame
        self.min_view_cos = min_view_cos                 # drop faces seen too edge-on (bad corners)
        self.P1 = np.hstack([np.eye(3), np.zeros((3, 1))])
        self.P2 = rig.T_rl[:3, :]

    # ---- pieces
    def detect_pair(self, left, right):
        return detect(self.spec, left), detect(self.spec, right)

    def initial(self, dl, dr):
        common = sorted(set(dl) & set(dr))
        if common:
            xl = geom.undistort_pixels(self.rig.K_l, self.rig.d_l, np.vstack([dl[i] for i in common]))
            xr = geom.undistort_pixels(self.rig.K_r, self.rig.d_r, np.vstack([dr[i] for i in common]))
            X = geom.triangulate(self.P1, self.P2, xl, xr)
            M = np.vstack([self.model[i] for i in common])
            return _kabsch(M, X), 'stereo'
        eye, d, K, dist = max((('L', dl, self.rig.K_l, self.rig.d_l), ('R', dr, self.rig.K_r, self.rig.d_r)),
                              key=lambda e: len(e[1]))
        if not d:
            return None, ''
        obj = np.vstack([self.model[i] for i in d]).astype(np.float64)
        img = np.vstack([d[i] for i in d]).astype(np.float64)
        flag = cv2.SOLVEPNP_IPPE if len(d) == 1 else cv2.SOLVEPNP_SQPNP
        ok, rvec, tvec = cv2.solvePnP(obj, img, K, dist, flags=flag)
        if not ok:
            return None, ''
        T = geom.from_rvec(rvec, tvec)
        return (T if eye == 'L' else geom.inv(self.rig.T_rl) @ T), 'pnp-' + eye

    def residuals(self, T, dl, dr):
        out = []
        if dl:
            out.append((geom.project(self.rig.K_l, self.rig.d_l, T, np.vstack([self.model[i] for i in dl]))
                        - np.vstack([dl[i] for i in dl])).ravel())
        if dr:
            out.append((geom.project(self.rig.K_r, self.rig.d_r, self.rig.T_rl @ T, np.vstack([self.model[i] for i in dr]))
                        - np.vstack([dr[i] for i in dr])).ravel())
        return np.concatenate(out)

    def refine(self, T, dl, dr, iters=15):
        """Levenberg-Marquardt over a 6-vector perturbation (rotation vector, translation)."""
        def perturb(T, p):
            return geom.make_T(cv2.Rodrigues(p[:3])[0], p[3:]) @ T
        r = self.residuals(T, dl, dr)
        cost, lam = r @ r, 1e-3
        for _ in range(iters):
            J = np.empty((r.size, 6))
            for k in range(6):
                h = 1e-7 if k < 3 else 1e-7
                e = np.zeros(6)
                e[k] = h
                J[:, k] = (self.residuals(perturb(T, e), dl, dr) - r) / h
            A, g = J.T @ J, J.T @ r
            while True:
                step = -np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-12), g)
                Tn = perturb(T, step)
                rn = self.residuals(Tn, dl, dr)
                if rn @ rn < cost:
                    T, r, cost, lam = Tn, rn, rn @ rn, max(lam / 10, 1e-9)
                    break
                lam *= 10
                if lam > 1e6:
                    return T, r
            if np.abs(step).max() < 1e-10:
                break
        return T, r

    def _visible(self, T, d, T_cam=None):
        """Keep markers whose face is seen at a usable angle from that camera."""
        Tc = T if T_cam is None else T_cam @ T
        keep = {}
        for i, px in d.items():
            c = geom.apply(Tc, self.model[i]).mean(0)
            n = Tc[:3, :3] @ _outward(self.model[i])
            n /= np.linalg.norm(n)
            if -(n @ c) / np.linalg.norm(c) >= self.min_view_cos:
                keep[i] = px
        return keep

    # ---- all together
    def estimate(self, left, right, dets=None):
        dl, dr = dets if dets is not None else self.detect_pair(left, right)
        if not dl and not dr:
            return CubePose(False, reason='no cube markers')
        T, method = self.initial(dl, dr)
        if T is None:
            return CubePose(False, ids_l=sorted(dl), ids_r=sorted(dr), reason='initial pose failed')
        dl2, dr2 = self._visible(T, dl), self._visible(T, dr, self.rig.T_rl)
        if len(dl2) + len(dr2) == 0:
            dl2, dr2 = dl, dr
        T, r = self.refine(T, dl2, dr2)
        e = np.hypot(r[0::2], r[1::2])
        rms = float(np.sqrt(np.mean(e ** 2)))
        return CubePose(rms < 2.0, T, rms, float(e.max()), sorted(dl2), sorted(dr2), e.size, method,
                        '' if rms < 2.0 else f'residual {rms:.2f} px')


def repeatability(poses):
    """1-sigma scatter of a static series: position per axis (mm), 3D (mm), rotation (deg)."""
    Ts = [p.T_left_target for p in poses if p.ok]
    if len(Ts) < 2:
        return None
    P = np.array([T[:3, 3] for T in Ts]) * 1000
    R0 = Ts[0][:3, :3]
    rots = np.array([cv2.Rodrigues(R0.T @ T[:3, :3])[0].ravel() for T in Ts])
    rots -= rots.mean(0)
    sd = P.std(0, ddof=1)
    return {'n': len(Ts), 'mean_mm': P.mean(0).tolist(), 'sd_mm': sd.tolist(),
            'sd_3d_mm': float(np.sqrt((sd ** 2).sum())),
            'sd_rot_deg': float(np.degrees(np.sqrt((rots ** 2).sum(1).mean())))}
