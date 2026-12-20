"""Camera motion between still stops from the stop pictures alone (the truth VO is scored against).

Stereo SIFT points at each stop, matched between stops, pose from both eyes both ways (`relative`); then all pairs
together give one pose per stop (`graph`). A first guess per stop only rules out impossible matches (110 px gate, then
25 and 6 px around the picture's own answer). Things that moved between two pictures fall out as outliers.
"""
import cv2
import numpy as np

from . import geom


def points(left, right, rect, sift=None):
    """Stereo points of a full-size raw pair: X (rectified left camera, m), U (u, v, u in the right eye), descriptors."""
    K, f, b = rect.K, rect.K[0, 0], rect.baseline
    sift = sift or cv2.SIFT_create(12000, contrastThreshold=.01)
    l, r = rect(left, right)
    (kl, dl), (kr, dr) = sift.detectAndCompute(l, None), sift.detectAndCompute(r, None)
    X, U, S = [], [], []
    if dl is None or dr is None or len(kr) < 2:
        return np.zeros((0, 3)), np.zeros((0, 3)), np.zeros((0, 128), np.float32)
    for a, c in cv2.BFMatcher().knnMatch(dl, dr, k=2):
        if a.distance > .75 * c.distance:
            continue
        u, v = kl[a.queryIdx].pt, kr[a.trainIdx].pt
        d = u[0] - v[0]
        if abs(u[1] - v[1]) < 1.5 and d > f * b / 8:
            z = f * b / d
            X.append([(u[0] - K[0, 2]) * z / f, (u[1] - K[1, 2]) * z / K[1, 1], z]); U.append(u + (v[0],)); S.append(a.queryIdx)
    return np.array(X, float).reshape(-1, 3), np.array(U, float).reshape(-1, 3), dl[S]


def relative(A, B, M, rect, gates=(110, 25, 6)):
    """A, B: points() of two stops; M: guess of T (rectified camera B <- A).
    Returns (T rectified camera A <- B, n, median px, sd mm, sd deg), or None if too little is shared."""
    K, f, b = rect.K, rect.K[0, 0], rect.baseline
    if min(len(A[0]), len(B[0])) < 12:
        return None
    sim = np.sqrt(np.maximum(0, (A[2] ** 2).sum(1)[:, None] + (B[2] ** 2).sum(1)[None] - 2 * A[2] @ B[2].T))
    for gate in gates:
        Y = A[0] @ M[:3, :3].T + M[:3, 3]
        u = np.c_[f * Y[:, 0] / Y[:, 2] + K[0, 2], K[1, 1] * Y[:, 1] / Y[:, 2] + K[1, 2]]
        near = (Y[:, 2:] > .05) & (np.linalg.norm(u[:, None] - B[1][None, :, :2], axis=2) < gate) & \
            (np.abs(np.log(np.maximum(Y[:, 2:], 1e-3) / B[0][None, :, 2])) < .15)
        s2 = np.where(near, sim, 1e9)
        o, row = np.argsort(s2, 1)[:, :2], np.arange(len(u))
        d1, d2 = s2[row, o[:, 0]], s2[row, o[:, 1]]
        a = np.flatnonzero((d1 < 320) & (d1 < .85 * d2) & (np.argmin(s2, 0)[o[:, 0]] == row))
        c = o[a, 0]
        if len(a) < 12:
            return None
        ok, rv, t, inl = cv2.solvePnPRansac(A[0][a], B[1][c, :2], K, None, cv2.Rodrigues(M[:3, :3])[0], M[:3, 3:].copy(),
                                            useExtrinsicGuess=True, iterationsCount=3000, reprojectionError=4, confidence=.9999)
        if not ok or inl is None or len(inl) < 10:
            return None
        M = geom.from_rvec(rv, t)
    a, c, x = a[inl.ravel()], c[inl.ravel()], np.r_[rv.ravel(), t.ravel()]

    def res(x):                                  # both ways, left and right eyes
        R, e = cv2.Rodrigues(x[:3])[0], []
        for Y, uv in ((A[0][a] @ R.T + x[3:], B[1][c]), ((B[0][c] - x[3:]) @ R, A[1][a])):
            e.append(np.c_[f * Y[:, 0] / Y[:, 2] + K[0, 2] - uv[:, 0], K[1, 1] * Y[:, 1] / Y[:, 2] + K[1, 2] - uv[:, 1],
                           f * (Y[:, 0] - b) / Y[:, 2] + K[0, 2] - uv[:, 2]].ravel())
        return np.concatenate(e)
    for trim in range(4):
        for _ in range(20 if not trim else 8):
            e = res(x)
            w = 1 / np.maximum(1, np.abs(e))
            J = np.array([(res(x + np.eye(6)[k] * 1e-6) - e) / 1e-6 for k in range(6)]).T
            H = J.T @ (w[:, None] * J)
            x = x - np.linalg.solve(H, J.T @ (w * e))
        each = np.abs(res(x)).reshape(2, -1, 3).max((0, 2))      # per point; what moved a little passes the RANSAC: drop it
        good = each < max(1., 3 * np.median(each))
        if trim == 3 or good.all() or good.sum() < max(10, .5 * len(inl)):
            break
        a, c = a[good], c[good]
    e = res(x)
    sd = np.sqrt(np.diag(np.linalg.inv(H)) * np.median(np.abs(e)) ** 2 * 2.2 * 2)
    return (geom.inv(geom.from_rvec(x[:3], x[3:])), len(a), float(np.median(np.abs(e))),
            float(1000 * np.linalg.norm(sd[3:])), float(np.degrees(np.linalg.norm(sd[:3]))))


def _log(R):
    return cv2.Rodrigues(R)[0].ravel()


def graph(pairs, start, max_sd_mm=60., max_px=3.):
    """One pose per stop (T stop 0 <- stop i) from the pairs {'i-j': {T, sd_mm, sd_deg, med_px}}, robust least squares.
    start: first guess per stop. Returns poses and their sd (mm, deg). Raises ValueError if a stop has no usable pair."""
    n, start = len(start), [np.array(t, float) for t in start]
    P = [geom.inv(start[0]) @ t for t in start]
    E = [(*map(int, k.split('-')), np.array(q['T'], float), max(q['sd_mm'], .5) / 1000, np.radians(max(q['sd_deg'], .03)))
         for k, q in pairs.items() if q['sd_mm'] < max_sd_mm and q['med_px'] < max_px]
    linked = {0}
    while True:
        more = {b for i, j, *_ in E for a, b in ((i, j), (j, i)) if a in linked} - linked
        if not more:
            break
        linked |= more
    if len(linked) < n:
        raise ValueError(f'stops {sorted(set(range(n)) - linked)} share too little with the others')

    def resid(P):
        return np.concatenate([np.r_[(Q[:3, 3] - M[:3, 3]) / a, _log(M[:3, :3].T @ Q[:3, :3]) / b]
                               for i, j, M, a, b in E for Q in (geom.inv(P[i]) @ P[j],)])

    def moved(T, d):
        return T @ geom.from_rvec(d[3:], d[:3])
    for _ in range(40):
        r = resid(P)
        w = np.repeat(1 / np.maximum(1, np.linalg.norm(r.reshape(-1, 6), axis=1) / 4), 6)
        J = np.zeros((len(r), 6 * (n - 1)))
        for k in range(6 * (n - 1)):
            Z, d = list(P), np.zeros(6)
            d[k % 6] = 1e-6
            Z[k // 6 + 1] = moved(P[k // 6 + 1], d)
            J[:, k] = (resid(Z) - r) / 1e-6
        H = J.T @ (w[:, None] * J)
        s = -np.linalg.solve(H, J.T @ (w * r))
        P = [P[0]] + [moved(P[q + 1], s[6 * q:6 * q + 6]) for q in range(n - 1)]
        if np.abs(s).max() < 1e-8:
            break
    v = np.diag(np.linalg.inv(H)).reshape(-1, 6) * max(1., np.median(r ** 2) / .455)
    return P, np.vstack([[0, 0], np.c_[1000 * np.sqrt(v[:, :3].sum(1)), np.degrees(np.sqrt(v[:, 3:].sum(1)))]])
