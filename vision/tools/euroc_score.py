"""Score a VO engine on EuRoC MAV drone flights (public dataset, ETH Zurich, doi 10.3929/ethz-b-000690084).

  python3 tools/euroc_score.py ~/parol6/data/euroc/V1_02_medium.zip --engine ours [--set max_depth_m=12] [--count N]
  engines: ours | ours_imu (ours + IMU, p6v/vio.py) | cu (cuVSLAM stereo) | cu_imu (cuVSLAM stereo + IMU), see p6v/cuvslam_vo.py
  --nvidia DIR: NVIDIA's recalibration (re_sensor_cam0/cam1/imu0.yaml) instead of the dataset's own

Error: rms position difference to the laser tracker / Vicon truth after the best turn + shift (no scaling) of the whole
path, the usual "ATE". (The file also has drift per 5 m; not to be used yet: it reads 1.5-3 % for every engine, likely a
fixed turn of 1-2 deg between the truth's camera and the real one, not settled.) Pictures are read straight from the zip. Writes <zip>_<tag>.json.
"""
import argparse
import csv
import io
import json
import sys
import time
import zipfile
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from p6v import geom  # noqa: E402
from p6v.exposure import Leveler  # noqa: E402


def quat_R(w, x, y, z):
    w, x, y, z = np.array([w, x, y, z], float) / np.linalg.norm([w, x, y, z])
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def align(P, Q):
    """Turn and shift (no scale) that lays points P on Q best."""
    p, q = P.mean(0), Q.mean(0)
    U, _, Vt = np.linalg.svd((Q - q).T @ (P - p))
    R = U @ np.diag([1, 1, np.sign(np.linalg.det(U @ Vt))]) @ Vt
    return R, q - R @ p


def score(t, T, gt_t, gt_T, step_m=5.0):
    """T: world <- camera per picture, gt_T: truth world <- camera at gt_t. Times in s."""
    i = np.clip(np.searchsorted(gt_t, t), 1, len(gt_t) - 1)
    i = np.where(np.abs(gt_t[i - 1] - t) < np.abs(gt_t[i] - t), i - 1, i)
    k = np.abs(gt_t[i] - t) < .01                                      # truth runs at 200 Hz
    T, G, t = T[k], gt_T[i[k]], t[k]
    R, s = align(T[:, :3, 3], G[:, :3, 3])
    e = np.linalg.norm(T[:, :3, 3] @ R.T + s - G[:, :3, 3], axis=1)
    way = np.r_[0, np.cumsum(np.linalg.norm(np.diff(G[:, :3, 3], axis=0), axis=1))]
    d = []
    for a in range(0, len(T), 20):
        b = int(np.searchsorted(way, way[a] + step_m))
        if b < len(T):
            D = geom.inv(geom.inv(G[a]) @ G[b]) @ (geom.inv(T[a]) @ T[b])
            d.append((np.linalg.norm(D[:3, 3]), np.degrees(geom.rotation_angle(D[:3, :3]))))
    d = np.array(d) if d else np.full((1, 2), np.nan)
    return dict(ate_m=float(np.sqrt((e ** 2).mean())), max_m=float(e.max()), path_m=float(way[-1]), frames=int(len(T)),
                drift_pct=float(100 * np.median(d[:, 0]) / step_m), turn_deg_per_m=float(np.median(d[:, 1]) / step_m))


def remember(mem, e):
    """One picture of the estimate below through the memory layer. Returns map <- camera."""
    dt = 0. if getattr(mem, 't', None) is None else e['t'] - mem.t
    mem.t = e['t']
    if not mem.n:
        mem.n = e['n'] - 1
    mem.move(e['T'], e['up'], dt, e['level'], e['ok'])
    for v in e['left']:
        if e['level'] != 'bad':
            mem.store(v['img'], v['T'], v['uv'], v['X'], v['seen'], v['n'])
    if e['img'] is not None:
        mem.look(e['img'])
    return mem.T


def main():
    import yaml                                                        # Jetson only; the tests need just score()
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('zip'); ap.add_argument('--engine', choices=['ours', 'ours_imu', 'cu', 'cu_imu'], default='ours')
    ap.add_argument('--set', action='append', default=[]); ap.add_argument('--nvidia')
    ap.add_argument('--level', action='store_true', help='even out brightness jumps between pictures')
    ap.add_argument('--gyro', action='store_true', help='ours: turn between pictures from the gyro as the starting guess')
    ap.add_argument('--start', type=int, default=0); ap.add_argument('--count', type=int)
    ap.add_argument('--tag', default='')
    ap.add_argument('--fault', help='spoil the pictures for a while (ours only): kind:share:t0:t1, p6v/faults.py')
    ap.add_argument('--imu-fault', help='ours_imu: an IMU not fixed to the cameras, e.g. angle:1,time:5 (p6v/faults.py)')
    ap.add_argument('--memory', action='store_true', help='ours_imu: landmark memory on top (p6v/memory.py); its settings: --set mem.KEY=V')
    ap.add_argument('--dump', help='ours_imu: record what the memory layer needs, for tools/memory_replay.py')
    ap.add_argument('--out', help='folder for the result file (default: beside the zip)')
    a = ap.parse_args()
    z = zipfile.ZipFile(a.zip)
    rd = lambda n: z.read(n).decode()
    rows = lambda n: [r for r in csv.reader(io.StringIO(rd(n))) if r and not r[0].startswith('#')]
    sens = {s: yaml.safe_load(rd(f'mav0/{s}/sensor.yaml').replace('%YAML:1.0', '')) for s in ('cam0', 'cam1', 'imu0')}
    M = lambda c: np.array(c['T_BS']['data'], float).reshape(4, 4)
    TB0 = M(sens['cam0'])                                              # body (IMU) <- cam0, for the truth
    T01, T0I, cal = geom.inv(TB0) @ M(sens['cam1']), geom.inv(TB0) @ M(sens['imu0']), sens
    if a.nvidia:                                                       # theirs are given in cam0, fisheye model
        cal = {s: yaml.safe_load((Path(a.nvidia) / f're_sensor_{s}.yaml').read_text()) for s in sens}
        T01, T0I = M(cal['cam1']), M(cal['imu0'])
    size = tuple(cal['cam0']['resolution'])
    K = [np.array([[f, 0, u], [0, g, v], [0, 0, 1.]]) for f, g, u, v in (cal[c]['intrinsics'] for c in ('cam0', 'cam1'))]
    D = [np.array(cal[c]['distortion_coefficients'], float) for c in ('cam0', 'cam1')]
    r1 = {int(r[0]): r[1].strip() for r in rows('mav0/cam1/data.csv')}
    pics = [(int(r[0]), r[1].strip(), r1[int(r[0])]) for r in rows('mav0/cam0/data.csv') if int(r[0]) in r1]
    pics = pics[a.start:][:a.count]
    C = geom.make_T(np.eye(3))                                         # cam0 <- camera the engine reports
    imu, turn_off = [], []
    if a.engine.startswith('ours'):
        from p6v.vo import Settings, StereoVO
        from p6v.vio import StereoVIO, VioSettings
        st = VioSettings() if a.engine == 'ours_imu' else Settings()
        for kv in a.set:
            k, v = kv.split('=', 1)
            if k.startswith('mem.'):
                continue
            cur = getattr(st, k)
            setattr(st, k, bool(float(v)) if isinstance(cur, bool) else type(cur)(float(v)))
        X = geom.inv(T01)
        sr = cv2.fisheye.stereoRectify if a.nvidia else cv2.stereoRectify
        und = cv2.fisheye.initUndistortRectifyMap if a.nvidia else cv2.initUndistortRectifyMap
        o = (sr(K[0], D[0], K[1], D[1], size, X[:3, :3], X[:3, 3:], flags=cv2.CALIB_ZERO_DISPARITY, balance=0.) if a.nvidia
             else sr(K[0], D[0], K[1], D[1], size, X[:3, :3], X[:3, 3:], flags=cv2.CALIB_ZERO_DISPARITY, alpha=0))
        R1, R2, P1, P2 = o[:4]
        maps = [und(k, d, R, P[:3, :3], size, cv2.CV_32FC1) for k, d, R, P in zip(K, D, (R1, R2), (P1, P2))]
        C = geom.make_T(R1.T)
        T_ci = geom.make_T(R1) @ (T0I if a.nvidia else geom.inv(TB0))              # rectified left camera <- IMU
        from p6v.faults import Fault, ImuFault
        loose = ImuFault(a.imu_fault) if a.imu_fault else None
        if loose:
            T_ci = loose.told(T_ci)
        vo = (StereoVIO(P1[:3, :3], -P2[0, 3] / P2[0, 0], T_ci, st) if a.engine == 'ours_imu'
              else StereoVO(P1[:3, :3], -P2[0, 3] / P2[0, 0], st))
        mem = tape = None
        if a.memory or a.dump:
            from p6v.memory import Memory, MemorySettings
            vo.leaving, ms_ = [], MemorySettings()
            for k, v in (kv[4:].split('=', 1) for kv in a.set if kv.startswith('mem.')):
                setattr(ms_, k, type(getattr(ms_, k))(float(v)))
            mem = Memory(P1[:3, :3], -P2[0, 3] / P2[0, 0], ms_) if a.memory else None
            tape = [] if a.dump else None
        info = dict(f=P1[0, 0], baseline=-P2[0, 3] / P2[0, 0], settings=a.set)

        gr = np.array([r[:8] for r in rows('mav0/state_groundtruth_estimate0/data.csv')], object)
        gn = gr[:, 0].astype(np.int64)

        def where(s):                                                  # the true rectified left camera, for things put in the world
            v = gr[min(len(gn) - 1, int(np.searchsorted(gn, pics[0][0] + int(s * 1e9)))), 1:].astype(float)
            return geom.make_T(quat_R(*v[3:7]), v[:3]) @ TB0 @ C
        fault = Fault(a.fault, P1[0, 0], info['baseline'], size, K=P1[:3, :3], where=where) if a.fault else lambda t, L, R: (L, R)
        rect = lambda s, L, R: fault(s, *(cv2.remap(i, *m, cv2.INTER_LINEAR) for i, m in zip((L, R), maps)))
        aid, last_t = None, [None]
        if a.gyro:
            from p6v.gyro import GyroAid
            aid = GyroAid(R1 @ TB0[:3, :3].T if not a.nvidia else R1 @ T0I[:3, :3])
            g = np.array([r[:4] for r in rows('mav0/imu0/data.csv')], object)
            aid.add((g[:, 0].astype(np.int64) - pics[0][0]) / 1e9, g[:, 1:].astype(float))

        if a.engine == 'ours_imu':
            g = np.array([r[:7] for r in rows('mav0/imu0/data.csv')], object)
            g = g[g[:, 0].astype(np.int64) > pics[0][0] - 10 ** 8]
            it = (g[:, 0].astype(np.int64) - pics[0][0]) / 1e9
            g, fed = g[:, 1:].astype(float), [0]
            if loose:
                it, w, acc = loose.readings(it, g[:, :3], g[:, 3:])
                g = np.hstack([w, acc])

        def step(t, L, R):
            s = (t - pics[0][0]) / 1e9
            if a.engine == 'ours_imu':
                e = int(np.searchsorted(it, s + 1e-6)) + bool(loose)       # not in step with the pictures: one more covers them
                vo.add_imu(it[fed[0]:e], g[fed[0]:e, :3], g[fed[0]:e, 3:])
                fed[0] = e
                L, R = rect(s, L, R)
                f = vo.process(L, R, s)
                if (mem or tape is not None) and vo.g is not None:
                    e = dict(T=f.T_world_cam.copy(), up=-vo.g, t=s, level=f.trust, ok=f.ok, img=L if f.keyframe else None, left=vo.leaving[:], n=vo.n, sign=dict(vo.signs[-1]))
                    vo.leaving.clear()
                    if tape is not None:
                        tape.append(e)
                    if mem:
                        return remember(mem, e), f.ok
                elif tape is not None:
                    tape.append(dict(T=f.T_world_cam.copy(), t=s))
                return f.T_world_cam, f.ok
            dR = aid.turn(last_t[0], s) if aid and last_t[0] is not None else None
            T0 = vo.T.copy()
            f = vo.process(*rect(s, L, R), dR=dR)
            if dR is not None:
                D = (geom.inv(T0) @ f.T_world_cam)[:3, :3]
                turn_off.append(np.degrees(geom.rotation_angle(dR.T @ D)))
                if f.ok and not f.low and not f.keyframe:      # a keyframe also moves the pose by the adjustment
                    aid.learn(dR, D, s - last_t[0])
            last_t[0] = s
            return f.T_world_cam, f.ok
    else:
        from p6v.cuvslam_vo import load
        cu = load()
        from scipy.spatial.transform import Rotation
        pose = lambda T: cu.Pose(rotation=Rotation.from_matrix(T[:3, :3]).as_quat(), translation=T[:3, 3])
        dist = lambda d: (cu.Distortion(cu.Distortion.Model.Fisheye, list(d)) if a.nvidia
                          else cu.Distortion(cu.Distortion.Model.Brown, [d[0], d[1], 0., d[2], d[3]]))
        cams = [cu.Camera(size=size, principal=(k[0, 2], k[1, 2]), focal=(k[0, 0], k[1, 1]), rig_from_camera=pose(T),
                          distortion=dist(d)) for k, d, T in zip(K, D, (np.eye(4), T01))]
        c, inertial = cal['imu0'], a.engine == 'cu_imu'
        ic = cu.ImuCalibration(rig_from_imu=pose(T0I), frequency=c['rate_hz'],
                               **{k: c[k] for k in ('gyroscope_noise_density', 'gyroscope_random_walk',
                                                    'accelerometer_noise_density', 'accelerometer_random_walk')})
        mode = cu.Tracker.OdometryMode.Inertial if inertial else cu.Tracker.OdometryMode.Multicamera
        tr = cu.Tracker(cu.Rig(cameras=cams, imus=[ic] if inertial else []),
                        cu.Tracker.OdometryConfig(async_sba=False, rectified_stereo_camera=False, odometry_mode=mode))
        if inertial:
            imu = [(int(r[0]), np.array(r[1:7], float)) for r in rows('mav0/imu0/data.csv')]
            imu = [m for m in imu if pics[0][0] <= m[0]]
        info, last = {}, [np.eye(4)]

        def step(t, L, R):
            while imu and imu[0][0] <= t:
                ts, v = imu.pop(0)
                m = cu.ImuMeasurement()
                m.timestamp_ns, m.angular_velocities, m.linear_accelerations = ts, v[:3], v[3:]
                tr.register_imu_measurement(0, m)
            p = tr.track(t, [L, R])[0].world_from_rig
            if p is not None:
                last[0] = geom.make_T(Rotation.from_quat(p.pose.rotation).as_matrix(), p.pose.translation)
            return last[0], p is not None
    ts, Ts, lost, ms = [], [], 0, []
    level = Leveler() if a.level else lambda L, R: (L, R)
    rdimg = lambda c, n: cv2.imdecode(np.frombuffer(z.read(f'mav0/{c}/data/{n}'), np.uint8), cv2.IMREAD_GRAYSCALE)
    for n, (t, l, r) in enumerate(pics):
        L, R = rdimg('cam0', l), rdimg('cam1', r)
        t0 = time.perf_counter()
        T, ok = step(t, *level(L, R))
        ms.append(1000 * (time.perf_counter() - t0))
        lost += not ok
        ts.append(t); Ts.append(T @ geom.inv(C))
        if n % 500 == 499:
            print(f'  {n + 1}/{len(pics)}', flush=True)
    g = np.array([r[:8] for r in rows('mav0/state_groundtruth_estimate0/data.csv')], object)
    gt = np.array([int(v) for v in g[:, 0]]); t0 = gt[0]
    G = np.array([geom.make_T(quat_R(*v[3:7]), v[:3]) @ TB0 for v in g[:, 1:].astype(float)])
    if a.dump:
        import pickle
        for e in tape:
            for d in [e] + e.get('left', []):
                if d.get('img') is not None:
                    d['img'] = cv2.imencode('.png', d['img'])[1]
        Path(a.dump).write_bytes(pickle.dumps(dict(tape=tape, K=P1[:3, :3], b=info['baseline'], C=C, t=np.array([(t - t0) / 1e9 for t in ts]), gt=(gt - t0) / 1e9, G=G)))
    s = score(np.array([(t - t0) / 1e9 for t in ts]), np.array(Ts), (gt - t0) / 1e9, G)
    s.update(lost=lost, ms=float(np.median(ms)), seq=Path(a.zip).stem, engine=a.engine, nvidia_cal=bool(a.nvidia), fault=a.fault, imu_fault=a.imu_fault, signs=vo.signs if a.engine == 'ours_imu' else None, level=a.level, gyro=a.gyro, **info)
    tag = a.engine + ('_nv' if a.nvidia else '') + ('_level' if a.level else '') + ('_gyro' if a.gyro else '') + a.tag
    (Path(a.out or Path(a.zip).parent) / f'{Path(a.zip).stem}_{tag}.json').write_text(json.dumps(dict(s, t=ts, T=np.round(np.array(Ts), 6).tolist())))
    if a.engine == 'ours_imu':
        go = [x for x in vo.vi_log if 'start' in x]
        on = [x for x in vo.vi_log if 'imu_cost' in x]
        gs = np.array([x['g'] for x in on]) if on else np.zeros((1, 3)) + 1
        gs = gs / np.linalg.norm(gs, axis=1)[:, None]
        print('  gravity turned by', round(float(np.degrees(np.arccos(np.clip(gs @ gs[0], -1, 1))).max()), 2), 'deg in the map')
        print('  restarts', vo.restarts)
        print('  start tries', len(go), 'ok at picture', [x['frame'] for x in go if x['start']], '; windows', len(on), '; IMU misfit median',
              round(float(np.median([x['imu_cost'] for x in on])), 2) if on else None,
              '; last', {k: np.round(on[-1][k], 3).tolist() for k in ('bg', 'ba', 'g')} if on else go[-1:])
    if a.memory:
        print('  memory: views', len(mem.views), 'looks', len(mem.log), 'used', sum('used' in q for q in mem.log))
    print(f"{s['seq']:16s} {tag:14s} ATE {s['ate_m']:.3f} m (max {s['max_m']:.2f}), "
          f"path {s['path_m']:.0f} m, lost {lost}/{len(pics)}, {s['ms']:.1f} ms"
          + (f", VO turn against gyro: median {np.median(turn_off):.3f}, 99 % {np.percentile(turn_off, 99):.2f} deg, "
             f"bias {np.round(aid.bias, 3).tolist()}" if turn_off else ''))


if __name__ == '__main__':
    main()
