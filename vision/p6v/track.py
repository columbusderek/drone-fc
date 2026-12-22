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
    def __init__(self, spec, rig, min_view_cos=0.15, marker_gate_px=None, stereo_only=True, allow_mono=False,
                 joint_gate_px=None):
        self.spec, self.rig = spec, rig
        # One eye alone measures depth ~50x worse (one live frame 5.5 mm off): not a valid pose unless asked.
        self.allow_mono = allow_mono
        self.stereo_only = stereo_only
        # A marker seen by both eyes whose own four corners do not fit the model square within this RMS
        # is left out while another good marker is in view (2026-12-05: a shaded, off-centre label on
        # the -y face fitted at ~2 px and tripled the depth scatter).
        # joint_gate_px: the same for a marker's misfit in the fit of all markers together.  With labels placed
        # as drawn the joint misfit sat at ~1 px, the gate, and markers flickered in and out (2026-12-13: 6 of 18
        # loop goals lost); with measured labels it is ~0.6 px and both gates can stand clear of it.
        measured = bool(getattr(spec, 'measured_corners_m', None))
        self.marker_gate_px = marker_gate_px if marker_gate_px is not None else 1.3 if measured else 1.0
        self.joint_gate_px = joint_gate_px if joint_gate_px is not None else 1.5 if measured else self.marker_gate_px
        self.model = spec.corners()                     # {id: (4,3)} in the cube frame
        self.min_view_cos = min_view_cos                 # drop faces seen too edge-on (bad corners)
        self.P1 = np.hstack([np.eye(3), np.zeros((3, 1))])
        self.P2 = rig.T_rl[:3, :]

    # ---- pieces
    def detect_pair(self, left, right):
        return detect(self.spec, left), detect(self.spec, right)

    def detect_next(self, left, right, restart=False):
        """Consecutive frames; the C++ tracker (core.py) searches near the last markers here."""
        return self.detect_pair(left, right)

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

    def _res_jac(self, rv, tv, Ml, xl, Mr, xr):
        """Stacked residuals and their exact Jacobian w.r.t. (rvec, tvec) of T_left_target."""
        rs, Js = [], []
        if len(Ml):
            px, J = cv2.projectPoints(Ml, rv, tv, self.rig.K_l, self.rig.d_l)
            rs.append((px.reshape(-1, 2) - xl).ravel())
            Js.append(J[:, :6])
        if len(Mr):
            rv3, tv3, dr3dr1, dr3dt1, _, _, dt3dr1, dt3dt1, _, _ = cv2.composeRT(rv, tv, self._rv_rl, self._tv_rl)
            px, J = cv2.projectPoints(Mr, rv3, tv3, self.rig.K_r, self.rig.d_r)
            Jr, Jt = J[:, :3], J[:, 3:6]
            Js.append(np.hstack([Jr @ dr3dr1 + Jt @ dt3dr1, Jr @ dr3dt1 + Jt @ dt3dt1]))
            rs.append((px.reshape(-1, 2) - xr).ravel())
        return np.concatenate(rs), np.vstack(Js)

    def refine(self, T, dl, dr, iters=20):
        """Levenberg-Marquardt on the reprojection error of all corners in both eyes, over the rotation
        vector and translation of T_left_target, with exact Jacobians from cv2.projectPoints/composeRT."""
        if not hasattr(self, '_rv_rl'):
            self._rv_rl, self._tv_rl = [x.reshape(3, 1) for x in geom.to_rvec(self.rig.T_rl)]
        st = lambda d: (np.vstack([self.model[i] for i in d]) if d else np.zeros((0, 3)),
                        np.vstack([d[i] for i in d]) if d else np.zeros((0, 2)))
        (Ml, xl), (Mr, xr) = st(dl), st(dr)
        rv, tv = [x.reshape(3, 1) for x in geom.to_rvec(T)]
        r, J = self._res_jac(rv, tv, Ml, xl, Mr, xr)
        cost, lam = r @ r, 1e-3
        for _ in range(iters):
            A, g = J.T @ J, J.T @ r
            while True:
                step = -np.linalg.solve(A + lam * np.diag(np.diag(A) + 1e-12), g)
                rv2, tv2 = rv + step[:3, None], tv + step[3:, None]
                r2, J2 = self._res_jac(rv2, tv2, Ml, xl, Mr, xr)
                if r2 @ r2 <= cost:
                    rv, tv, r, J, lam = rv2, tv2, r2, J2, max(lam / 10, 1e-9)
                    done = cost - r2 @ r2 < 1e-12 * max(cost, 1e-12) or np.abs(step).max() < 1e-12
                    cost = r2 @ r2
                    break
                lam *= 10
                if lam > 1e8:
                    return geom.from_rvec(rv, tv), r
            if done:
                break
        return geom.from_rvec(rv, tv), r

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

    def _marker_rms(self, T, eye, i, d):
        if eye == 'L':
            px = geom.project(self.rig.K_l, self.rig.d_l, T, self.model[i])
        else:
            px = geom.project(self.rig.K_r, self.rig.d_r, self.rig.T_rl @ T, self.model[i])
        return float(np.sqrt(np.mean(np.sum((px - d[i]) ** 2, 1))))

    def marker_fit(self, T, i, dl, dr):
        """RMS (px) of marker i fitted on its own, starting from pose T (needs both eyes)."""
        a, b = {i: dl[i]}, {i: dr[i]}
        _, r = self.refine(T, a, b, iters=10)
        return float(np.sqrt(np.mean(r ** 2) * 2))

    def _gate(self, T, dl, dr):
        both = sorted(set(dl) & set(dr))
        if len(set(dl) | set(dr)) < 2 or not both:
            return dl, dr
        bad = [i for i in both if self.marker_fit(T, i, dl, dr) > self.marker_gate_px]
        if len(bad) == len(set(dl) | set(dr)):
            return dl, dr                                   # nothing better: keep all, the residual will tell
        return {k: v for k, v in dl.items() if k not in bad}, {k: v for k, v in dr.items() if k not in bad}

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
        dl2, dr2 = self._gate(T, dl2, dr2)
        if self.stereo_only:
            # Markers seen by both eyes carry the depth; a marker seen by one eye only (usually at a grazing
            # angle) adds little but brings its placement error with it, and flickering in and out it made
            # the pose jump (static 2026-12-06: 0.32 mm z jitter with, 0.04 mm without).
            both = set(dl2) & set(dr2)
            if both:
                dl2, dr2 = {k: v for k, v in dl2.items() if k in both}, {k: v for k, v in dr2.items() if k in both}
        T, r = self.refine(T, dl2, dr2)
        while len(dl2) + len(dr2) > 1:                      # prune the worst marker (either eye) over the gate
            worst = max(((eye, i, self._marker_rms(T, eye, i, d)) for eye, d in (('L', dl2), ('R', dr2)) for i in d),
                        key=lambda w: w[2])
            if worst[2] <= self.joint_gate_px:
                break
            if self.stereo_only and set(dl2) & set(dr2):
                if len(set(dl2) | set(dr2)) == 1:           # the last marker: keep both eyes, the residual will tell
                    break
                dl2.pop(worst[1], None)                     # out of both eyes: one eye's leftover is no use
                dr2.pop(worst[1], None)
            else:
                (dl2 if worst[0] == 'L' else dr2).pop(worst[1])
            T, r = self.refine(T, dl2, dr2)
        e = np.hypot(r[0::2], r[1::2])
        rms = float(np.sqrt(np.mean(e ** 2)))
        ok, why = rms < 2.0, '' if rms < 2.0 else f'residual {rms:.2f} px'
        if ok and not (set(dl2) & set(dr2)) and not self.allow_mono:
            ok, why = False, 'one eye only'
        return CubePose(ok, T, rms, float(e.max()), sorted(dl2), sorted(dr2), e.size,
                        method if (set(dl2) & set(dr2)) else 'mono', why)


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
