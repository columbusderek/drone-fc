"""Frames, poses and camera geometry.

Conventions (docs/CONVENTIONS.md): SI units (m, rad) inside the code; degrees only at the UI.
T_a_b is a 4x4 homogeneous transform that maps a point expressed in frame b into frame a:
p_a = T_a_b @ p_b. So T_a_c = T_a_b @ T_b_c. Camera frames follow OpenCV: x right, y down,
z forward (optical axis).
"""
import cv2
import numpy as np


def make_T(R=None, t=None):
    T = np.eye(4)
    if R is not None:
        T[:3, :3] = R
    if t is not None:
        T[:3, 3] = np.ravel(t)
    return T


def inv(T):
    R, t = T[:3, :3], T[:3, 3]
    return make_T(R.T, -R.T @ t)


def from_rvec(rvec, tvec):
    R, _ = cv2.Rodrigues(np.asarray(rvec, float).reshape(3, 1))
    return make_T(R, tvec)


def to_rvec(T):
    rvec, _ = cv2.Rodrigues(T[:3, :3])
    return rvec.ravel(), T[:3, 3].copy()


def rot_xyz(rx, ry, rz):
    """Rotation from x-y-z Euler angles in radians (R = Rz @ Ry @ Rx)."""
    cx, sx, cy, sy, cz, sz = np.cos(rx), np.sin(rx), np.cos(ry), np.sin(ry), np.cos(rz), np.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def rotation_angle(R):
    return float(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))


def apply(T, points):
    P = np.asarray(points, float).reshape(-1, 3)
    return P @ T[:3, :3].T + T[:3, 3]


def project(K, dist, T_cam_world, points_world):
    """Pixels (N,2) of world points through a distorted pinhole camera."""
    rvec, tvec = to_rvec(T_cam_world)
    px, _ = cv2.projectPoints(np.asarray(points_world, float).reshape(-1, 1, 3), rvec, tvec,
                              np.asarray(K, float), np.asarray(dist, float))
    return px.reshape(-1, 2)


def triangulate(P1, P2, x1, x2):
    """Linear (DLT) triangulation of matched undistorted pixels with 3x4 projection matrices."""
    X = cv2.triangulatePoints(np.asarray(P1, float), np.asarray(P2, float),
                              np.asarray(x1, float).reshape(-1, 2).T, np.asarray(x2, float).reshape(-1, 2).T)
    return (X[:3] / X[3]).T


def undistort_pixels(K, dist, pixels, R=None, P=None):
    """Distorted pixels -> undistorted (and optionally rectified) pixels, or normalized coords if P is None."""
    pts = np.asarray(pixels, float).reshape(-1, 1, 2)
    K, dist = np.asarray(K, float), np.asarray(dist, float)
    crit = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 40, 1e-10)
    if hasattr(cv2, "undistortPointsIter"):
        # OpenCV 4.x (JetPack system build): the criteria overload is only bound under this name and needs
        # explicit R and P; identity gives the same result as None (P = I -> normalized coords).
        eye = np.eye(3)
        out = cv2.undistortPointsIter(pts, K, dist, eye if R is None else np.asarray(R, float),
                                      eye if P is None else np.asarray(P, float), crit)
    else:  # OpenCV 5.x: undistortPoints takes criteria directly
        out = cv2.undistortPoints(pts, K, dist, R=R, P=P, criteria=crit)
    return out.reshape(-1, 2)
