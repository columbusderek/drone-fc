"""Mono and stereo ChArUco calibration with the REQ-A4 quality checks.

REQ-A4: reprojection <= 0.3 px RMS; rectified epipolar error <= 0.5 px; a known distance at
0.5-1 m within 0.2 %.
"""
import datetime as _dt
import json
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

from . import geom
from .board import BoardSpec, Detector

LIMITS = dict(reprojection_rms_px=0.3, epipolar_px=0.5, known_distance_pct=0.2)
CRIT = (cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 200, 1e-12)


@dataclass
class Detection:
    name: str
    ids: np.ndarray
    px: np.ndarray


@dataclass
class Mono:
    K: np.ndarray
    dist: np.ndarray
    rms: float
    per_view_rms: list
    used: list            # names of views kept
    rejected: list = field(default_factory=list)
    coverage: float = 0.0


def detect_pairs(pairs, spec, min_corners=12, log=print):
    """pairs: iterable of (name, left_gray, right_gray). Returns (left dets, right dets, image size)."""
    det = Detector(spec)
    L, R, size = [], [], None
    for name, l_img, r_img in pairs:
        size = (l_img.shape[1], l_img.shape[0])
        li, lp = det.detect(l_img)
        ri, rp = det.detect(r_img)
        log(f'  {name}: left {len(li):3d}  right {len(ri):3d} corners')
        if len(li) >= min_corners:
            L.append(Detection(name, li, lp))
        if len(ri) >= min_corners:
            R.append(Detection(name, ri, rp))
    return L, R, size


def coverage(dets, size, grid=(8, 5)):
    """Fraction of a grid over the image that contains at least one detected corner."""
    w, h = size
    hit = np.zeros(grid[::-1], bool)
    for d in dets:
        gx = np.clip((d.px[:, 0] / w * grid[0]).astype(int), 0, grid[0] - 1)
        gy = np.clip((d.px[:, 1] / h * grid[1]).astype(int), 0, grid[1] - 1)
        hit[gy, gx] = True
    return float(hit.mean())


def _obj(spec, ids):
    return spec.corners_m()[ids].astype(np.float32).reshape(-1, 1, 3)


def calibrate_mono(dets, spec, size, flags=0, reject_factor=3.0, reject_floor_px=0.2, log=print):
    """Calibrate one camera; drop views whose RMS exceeds reject_factor x median, once."""
    dets = list(dets)
    rejected = []
    for _ in range(2):
        obj = [_obj(spec, d.ids) for d in dets]
        img = [d.px.astype(np.float32).reshape(-1, 1, 2) for d in dets]
        rms, K, dist, rvecs, tvecs, _, _, per_view = cv2.calibrateCameraExtended(
            obj, img, size, None, None, flags=flags, criteria=CRIT)
        per_view = per_view.ravel()
        med = float(np.median(per_view))
        bad = [i for i, e in enumerate(per_view) if e > max(reject_factor * med, reject_floor_px)]
        if not bad or len(dets) - len(bad) < 8:
            break
        rejected += [dets[i].name for i in bad]
        log(f'  rejecting {len(bad)} view(s) with per-view RMS > max({reject_factor:.0f} x median, {reject_floor_px} px): {[dets[i].name for i in bad]}')
        dets = [d for i, d in enumerate(dets) if i not in bad]
    return Mono(K, dist.ravel(), float(rms), per_view.tolist(), [d.name for d in dets], rejected,
                coverage(dets, size))


def _common(dl, dr):
    ids, il, ir = np.intersect1d(dl.ids, dr.ids, return_indices=True)
    return ids, dl.px[il], dr.px[ir]


def calibrate_stereo(L, R, spec, size, flags_mono=0, min_common=12, log=print):
    """Full stereo calibration and REQ-A4 report. Returns a JSON-ready dict."""
    log('Left intrinsics')
    ml = calibrate_mono(L, spec, size, flags_mono, log=log)
    log(f'  RMS {ml.rms:.3f} px over {len(ml.used)} views, coverage {ml.coverage:.0%}')
    log('Right intrinsics')
    mr = calibrate_mono(R, spec, size, flags_mono, log=log)
    log(f'  RMS {mr.rms:.3f} px over {len(mr.used)} views, coverage {mr.coverage:.0%}')
    rl = {d.name: d for d in L if d.name in ml.used}
    rr = {d.name: d for d in R if d.name in mr.used}
    names, obj, il, ir, id_list = [], [], [], [], []
    for name in sorted(set(rl) & set(rr)):
        ids, pl, pr = _common(rl[name], rr[name])
        if len(ids) < min_common:
            continue
        names.append(name)
        id_list.append(ids)
        obj.append(_obj(spec, ids))
        il.append(pl.astype(np.float32).reshape(-1, 1, 2))
        ir.append(pr.astype(np.float32).reshape(-1, 1, 2))
    if len(names) < 6:
        raise ValueError(f'Only {len(names)} stereo pairs with >= {min_common} common corners; need >= 6')
    log(f'Stereo extrinsics from {len(names)} pairs')
    # Extrinsics with intrinsics fixed, then a joint refinement from the mono intrinsics.
    rms0, *_ , Rs, Ts, E, F = cv2.stereoCalibrate(obj, il, ir, ml.K, ml.dist, mr.K, mr.dist, size,
                                                  flags=cv2.CALIB_FIX_INTRINSIC, criteria=CRIT)
    rms, K1, D1, K2, D2, Rs, Ts, E, F = cv2.stereoCalibrate(
        obj, il, ir, ml.K.copy(), ml.dist.copy(), mr.K.copy(), mr.dist.copy(), size,
        flags=cv2.CALIB_USE_INTRINSIC_GUESS, criteria=CRIT)
    log(f'  stereo RMS {rms:.3f} px (intrinsics fixed: {rms0:.3f})')
    D1, D2 = D1.ravel(), D2.ravel()
    R1, R2, P1, P2, Q, roi1, roi2 = cv2.stereoRectify(K1, D1, K2, D2, size, Rs, Ts, alpha=0)

    # Rectified epipolar error and known-distance check on every pair.
    epi, dist_err = [], []
    sq = spec.square_m
    nx, ny = spec.squares_x - 1, spec.squares_y - 1      # inner corners per row / per column
    for ids, pl, pr in zip(id_list, il, ir):
        ul = geom.undistort_pixels(K1, D1, pl, R1, P1)
        ur = geom.undistort_pixels(K2, D2, pr, R2, P2)
        epi.append(np.abs(ul[:, 1] - ur[:, 1]))
        X = geom.triangulate(P1, P2, ul, ur)
        z = float(np.median(X[:, 2]))
        # Known distances: the longest visible span on each row and column, compared with k squares.
        pos = {int(i): x for i, x in zip(ids, X)}
        errs = []
        for line in [[r * nx + c for c in range(nx)] for r in range(ny)] + \
                    [[r * nx + c for r in range(ny)] for c in range(nx)]:
            seen = [i for i in line if i in pos]
            if len(seen) < 2:
                continue
            a, b = seen[0], seen[-1]
            k = (b - a) if (b - a) < nx else (b - a) // nx
            if k < 3:
                continue
            errs.append((np.linalg.norm(pos[b] - pos[a]) - k * sq) / (k * sq))
        if errs:
            dist_err.append((z, float(np.median(np.abs(errs))) * 100, float(np.max(np.abs(errs))) * 100))
    epi = np.concatenate(epi)
    near = [e for e in dist_err if 0.5 <= e[0] <= 1.0] or dist_err
    report = dict(
        reprojection_rms_px=dict(left=ml.rms, right=mr.rms, stereo=float(rms)),
        epipolar_px=dict(mean=float(epi.mean()), p95=float(np.percentile(epi, 95)), max=float(epi.max())),
        known_distance_pct=dict(median_of_views=float(np.median([e[1] for e in near])),
                                worst_view=float(max(e[1] for e in near)),
                                views_0p5_to_1m=sum(1 for e in dist_err if 0.5 <= e[0] <= 1.0)),
        coverage=dict(left=ml.coverage, right=mr.coverage),
        views=dict(left=len(ml.used), right=len(mr.used), stereo=len(names),
                   rejected_left=ml.rejected, rejected_right=mr.rejected))
    report['pass'] = dict(
        reprojection=max(ml.rms, mr.rms, rms) <= LIMITS['reprojection_rms_px'],
        epipolar=report['epipolar_px']['p95'] <= LIMITS['epipolar_px'],
        known_distance=report['known_distance_pct']['median_of_views'] <= LIMITS['known_distance_pct'],
        coverage=min(ml.coverage, mr.coverage) >= 0.7)
    T_right_left = geom.make_T(Rs, Ts.ravel())
    return dict(
        schema='p6v.stereo_calibration/1',
        created=_dt.datetime.now().isoformat(timespec='seconds'),
        image_size=list(size), board=spec.__dict__, limits=LIMITS,
        left=dict(K=K1.tolist(), dist=D1.tolist()), right=dict(K=K2.tolist(), dist=D2.tolist()),
        T_right_left=T_right_left.tolist(), baseline_m=float(np.linalg.norm(Ts)),
        rectification=dict(R1=R1.tolist(), R2=R2.tolist(), P1=P1.tolist(), P2=P2.tolist(), Q=Q.tolist(),
                           roi_left=list(roi1), roi_right=list(roi2)),
        essential=E.tolist(), fundamental=F.tolist(),
        report=report, views_used=names)


def save(result, path):
    Path(path).write_text(json.dumps(result, indent=1) + '\n')


def load(path):
    return json.loads(Path(path).read_text())


def summary_lines(result):
    r = result['report']
    ok = lambda b: 'PASS' if b else 'FAIL'
    rep = r['reprojection_rms_px']
    return [
        f"Baseline {result['baseline_m'] * 1000:.2f} mm, image {result['image_size'][0]}x{result['image_size'][1]}",
        f"Reprojection RMS  left {rep['left']:.3f}  right {rep['right']:.3f}  stereo {rep['stereo']:.3f} px "
        f"(limit {LIMITS['reprojection_rms_px']})  {ok(r['pass']['reprojection'])}",
        f"Epipolar (rectified) mean {r['epipolar_px']['mean']:.3f}  p95 {r['epipolar_px']['p95']:.3f}  "
        f"max {r['epipolar_px']['max']:.3f} px (limit {LIMITS['epipolar_px']} at p95)  {ok(r['pass']['epipolar'])}",
        f"Known distance error median {r['known_distance_pct']['median_of_views']:.3f} %  worst view "
        f"{r['known_distance_pct']['worst_view']:.3f} % over {r['known_distance_pct']['views_0p5_to_1m']} views at "
        f"0.5-1 m (limit {LIMITS['known_distance_pct']} %)  {ok(r['pass']['known_distance'])}",
        f"Coverage left {r['coverage']['left']:.0%}  right {r['coverage']['right']:.0%} (want >= 70 %)  "
        f"{ok(r['pass']['coverage'])}",
        f"Views: left {r['views']['left']}, right {r['views']['right']}, stereo {r['views']['stereo']}; "
        f"rejected {r['views']['rejected_left'] + r['views']['rejected_right']}",
    ]
