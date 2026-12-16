"""Refresh the stereo pair's extrinsics only (each lens's intrinsics kept), from board pictures already taken.

    python tools/stereo_refresh.py DIR [DIR ...] [--hold-out DIR ...] [--calib configs/stereo_calibration.json]
                                   [--board configs/board.json] [--out new.json]

For when the eyes have moved against each other (a knock, the head mounted) but the lenses have not been refocused:
the 2026-12-16 hand-eye run found stereo distances ~0.03 * z^2 short of the left eye's own (PnP) distance, i.e. a
fixed disparity offset of a few px = a small turn of one eye. Pairs: any `*left*.png` with its `*right*` twin, in the
folders (recursively). Fit: cv2.stereoCalibrate with CALIB_FIX_INTRINSIC from the old T_right_left; rectification
recomputed. Report, old vs new, on the fit pictures and on --hold-out ones: rectified epipolar error, the board's
known spans triangulated (scale error, %), and stereo vs left-eye-alone distance of the board's middle (mm and per
z^2). Writes --out only when given; the report goes in its 'refresh' section.
"""
import argparse
import datetime as _dt
import json
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from p6v import geom  # noqa: E402
from p6v.board import BoardSpec, Detector  # noqa: E402
from p6v.depth import board_plane  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
CRIT = (cv2.TERM_CRITERIA_COUNT + cv2.TERM_CRITERIA_EPS, 200, 1e-9)


def find_pairs(folders):
    out = []
    for f in folders:
        for lp in sorted(Path(f).rglob('*left*.png')):
            rp = lp.with_name(lp.name.replace('left', 'right'))
            if rp.exists():
                out.append((str(lp.relative_to(Path(f).parent)), lp, rp))
    return out


def detect(pairs, spec, min_common=12):
    det, out = Detector(spec), []
    for name, lp, rp in pairs:
        L, R = cv2.imread(str(lp), cv2.IMREAD_GRAYSCALE), cv2.imread(str(rp), cv2.IMREAD_GRAYSCALE)
        dl, dr = det.detect(L), det.detect(R)
        common = np.intersect1d(dl[0], dr[0])
        if len(common) >= min_common:
            out.append(dict(name=name, dl=dl, dr=dr, size=(L.shape[1], L.shape[0])))
    return out


def rectify(cal):
    K1, D1, K2, D2 = [np.array(cal[e][k], float) for e in ('left', 'right') for k in ('K', 'dist')]
    T = np.array(cal['T_right_left'], float)
    R1, R2, P1, P2, Q, roi1, roi2 = cv2.stereoRectify(K1, D1, K2, D2, tuple(cal['image_size']), T[:3, :3].copy(), T[:3, 3].reshape(3, 1).copy(),
                                                      alpha=0)
    return dict(R1=R1, R2=R2, P1=P1, P2=P2, Q=Q, roi1=roi1, roi2=roi2, K1=K1, D1=D1, K2=K2, D2=D2)


def evaluate(cal, views, spec):
    """Per view: epipolar |dy| (px, rectified), known-span scale error (%), stereo minus one-eye distance (mm), z."""
    r = rectify(cal)
    nx, ny = spec.squares_x - 1, spec.squares_y - 1
    epi, rows = [], []
    for v in views:
        (il, pl), (ir, pr) = v['dl'], v['dr']
        ids = np.intersect1d(il, ir)
        xl, xr = pl[np.searchsorted(il, ids)], pr[np.searchsorted(ir, ids)]
        ul = geom.undistort_pixels(r['K1'], r['D1'], xl, r['R1'], r['P1'])
        ur = geom.undistort_pixels(r['K2'], r['D2'], xr, r['R2'], r['P2'])
        epi.append(np.abs(ul[:, 1] - ur[:, 1]))
        X = geom.triangulate(r['P1'], r['P2'], ul, ur)
        pos = {int(i): x for i, x in zip(ids, X)}
        errs = []
        for line in [[a * nx + c for c in range(nx)] for a in range(ny)] + [[a * nx + c for a in range(ny)]
                                                                          for c in range(nx)]:
            seen = [i for i in line if i in pos]
            if len(seen) < 2:
                continue
            a, b = seen[0], seen[-1]
            k = (b - a) if (b - a) < nx else (b - a) // nx
            if k >= 3:
                errs.append((np.linalg.norm(pos[b] - pos[a]) - k * spec.square_m) / (k * spec.square_m))
        fit = board_plane(cal, spec, v['dl'], v['dr'])
        dz = -fit[2] if fit else np.nan                  # board_plane gives one-eye minus stereo
        z = float(np.median(X[:, 2]))
        rows.append(dict(name=v['name'], z=z, scale_pct=float(np.median(errs)) * 100 if errs else np.nan,
                         stereo_minus_one_eye_mm=float(dz) * 1000, per_z2=float(dz) / z ** 2))
    epi = np.concatenate(epi) if epi else np.zeros(1)
    s = np.array([x['scale_pct'] for x in rows])
    d = np.array([x['stereo_minus_one_eye_mm'] for x in rows])
    return dict(views=len(rows), epipolar_p95_px=float(np.percentile(epi, 95)), epipolar_mean_px=float(epi.mean()),
                scale_pct_median=float(np.nanmedian(s)), scale_pct_abs_max=float(np.nanmax(np.abs(s))),
                stereo_minus_one_eye_mm_rms=float(np.sqrt(np.nanmean(d ** 2))),
                per_z2_median=float(np.nanmedian([x['per_z2'] for x in rows])), rows=rows)


def refresh(cal, views, spec):
    obj, il, ir = [], [], []
    for v in views:
        (a, pa), (b, pb) = v['dl'], v['dr']
        ids, ia, ib = np.intersect1d(a, b, return_indices=True)
        obj.append(spec.corners_m()[ids].astype(np.float32))
        il.append(pa[ia].astype(np.float32).reshape(-1, 1, 2))
        ir.append(pb[ib].astype(np.float32).reshape(-1, 1, 2))
    K1, D1, K2, D2 = [np.array(cal[e][k], float) for e in ('left', 'right') for k in ('K', 'dist')]
    T0 = np.array(cal['T_right_left'], float)
    rms, _, _, _, _, R, t, E, F = cv2.stereoCalibrate(
        obj, il, ir, K1, D1, K2, D2, tuple(cal["image_size"]),
        flags=cv2.CALIB_FIX_INTRINSIC, criteria=CRIT)
    new = json.loads(json.dumps(cal))
    T = geom.make_T(R, t.ravel())
    new['T_right_left'] = T.tolist()
    new['baseline_m'] = float(np.linalg.norm(t))
    new['essential'], new['fundamental'] = E.tolist(), F.tolist()
    r = rectify(new)
    new['rectification'] = dict(R1=r['R1'].tolist(), R2=r['R2'].tolist(), P1=r['P1'].tolist(), P2=r['P2'].tolist(),
                                Q=r['Q'].tolist(), roi_left=list(r['roi1']), roi_right=list(r['roi2']))
    dR = T0[:3, :3].T @ R
    change = dict(turn_deg=float(np.degrees(geom.rotation_angle(dR))),
                  turn_xyz_deg=np.round(np.degrees(cv2.Rodrigues(dR)[0].ravel()), 4).tolist(),
                  baseline_change_mm=float((np.linalg.norm(t) - np.linalg.norm(T0[:3, 3])) * 1000),
                  stereo_rms_px=float(rms))
    return new, change


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folders', nargs='+')
    ap.add_argument('--hold-out', nargs='*', default=[], help='folders checked but not fitted')
    ap.add_argument('--calib', default=str(ROOT / 'configs' / 'stereo_calibration.json'))
    ap.add_argument('--board', default=str(ROOT / 'configs' / 'board.json'))
    ap.add_argument('--out')
    a = ap.parse_args()
    cal, spec = json.loads(Path(a.calib).read_text()), BoardSpec.load(a.board)
    fit_v, hold_v = detect(find_pairs(a.folders), spec), detect(find_pairs(a.hold_out), spec)
    if len(fit_v) < 6:
        sys.exit(f'only {len(fit_v)} usable pairs (need 6+)')
    new, change = refresh(cal, fit_v, spec)
    lines = [f"{len(fit_v)} pairs fitted, {len(hold_v)} held out; eyes turned {change['turn_deg']:.3f} deg "
             f"{change['turn_xyz_deg']} (x, y, z in the left eye), baseline {change['baseline_change_mm']:+.2f} mm, "
             f"stereo RMS {change['stereo_rms_px']:.3f} px"]
    report = dict(change=change)
    for label, views in (('fitted', fit_v), ('held out', hold_v)):
        if not views:
            continue
        for which, c in (('old', cal), ('new', new)):
            e = evaluate(c, views, spec)
            report[f'{label} {which}'] = {k: v for k, v in e.items() if k != 'rows'}
            lines.append(f"  {label:8s} {which}: epipolar p95 {e['epipolar_p95_px']:.3f} px, known spans "
                         f"{e['scale_pct_median']:+.3f} % (worst {e['scale_pct_abs_max']:.3f}), stereo vs one eye "
                         f"{e['stereo_minus_one_eye_mm_rms']:.2f} mm rms ({e['per_z2_median']:+.4f} /m)")
    print('\n'.join(lines))
    if a.out:
        new['created'] = _dt.datetime.now().isoformat(timespec='seconds')
        new['refresh'] = dict(of=cal.get('created'), source=[str(f) for f in a.folders], hold_out=a.hold_out,
                              method='extrinsics only (cv2.stereoCalibrate CALIB_FIX_INTRINSIC), intrinsics as of',
                              report=report, log=lines)
        Path(a.out).write_text(json.dumps(new, indent=1) + '\n')
        print(f'wrote {a.out}')


if __name__ == '__main__':
    main()
