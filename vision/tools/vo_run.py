"""Run the VO prototype (p6v/vo.py) over a recording, on the Jetson (plan Step 8).

    python3 tools/vo_run.py ~/parol6/data/vo_<...> [--run vo_route_<stamp>] [--from-seq N] [--to-seq N]

Frames: <folder>/<run>/frames.bin if the run has its own (recorder after 2026-12-16 noon), else <folder>/frames.bin.
Span: by default from the run's first mark to its last (the arm is still at both). Rectified at half size with the
current configs/stereo_calibration.json. Writes vo_<run>.json next to marks.jsonl: one pose per frame (rectified
left camera, world = the first frame), with inliers / tracks / keyframes, plus the run's marks. parol6-generic/host/vo_eval.py
compares it with the arm.
"""
import argparse
import csv
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from p6v.vo import Rectifier, Settings, StereoVO, save_trajectory  # noqa: E402
from p6v.vo_record import read_frames, read_settings  # noqa: E402
from p6v.exposure import Leveler, Photometric  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder')
    ap.add_argument('--run', help='register run name (default: the run of the last mark)')
    ap.add_argument('--from-seq', type=int)
    ap.add_argument('--to-seq', type=int)
    ap.add_argument('--set', action='append', default=[], metavar='NAME=VALUE', help='override a vo.Settings field')
    ap.add_argument('--step', type=int, default=1,
                    help='use every Nth frame: N x faster motion between frames (simulated faster flight)')
    ap.add_argument('--tag', default='', help='suffix for the output file (vo_<run><tag>.json)')
    ap.add_argument('--engine', choices=['ours', 'cuvslam'], default='ours', help='cuvslam: NVIDIA cuVSLAM (p6v/cuvslam_vo.py)')
    ap.add_argument('--no-level', action='store_true',
                    help='do not even out brightness jumps in recordings without an exposure log')
    ap.add_argument('--no-photometric', action='store_true',
                    help='do not scale frames by the logged exposure x gain (recordings with auto exposure)')
    ap.add_argument('--calib', default=str(ROOT / 'configs' / 'stereo_calibration.json'))
    a = ap.parse_args()
    folder = Path(a.folder)
    marks = [json.loads(l) for l in open(folder / 'marks.jsonl') if l.strip()]
    run = a.run or next(m['meta'].get('run') for m in reversed(marks) if m.get('meta', {}).get('run'))
    latest = {}
    for m in marks:
        if m.get('meta', {}).get('run') == run:
            latest[m['index']] = m
    marks = [latest[k] for k in sorted(latest)]
    frames_dir = folder / run if (folder / run / 'frames.bin').exists() else folder
    rec = json.loads((frames_dir / 'record.json').read_text())
    # The first row itself, not record.json's first_seq: that can be one frame late (2026-12-17, recording start).
    with open(frames_dir / 'frames.csv', newline='') as f:
        seqs = [int(r['seq']) for r in csv.DictReader(f)]
    first_row_seq = seqs[0]
    s0 = a.from_seq or min(m['frame'] for m in marks)
    s1 = a.to_seq or max(m['frame'] for m in marks)
    row0 = s0 - first_row_seq
    if not 0 <= row0 < len(seqs) or seqs[row0] != s0:        # before the minutes of VO, not after
        sys.exit(f'frames {s0}..{s1} not found in {frames_dir} (rows hold {seqs[0]}..{seqs[-1]})')
    cal = json.loads(Path(a.calib).read_text())
    rect = Rectifier(cal, rec.get('scale', 0.5))
    if a.engine == 'cuvslam':
        from p6v import cuvslam_vo
    st = cuvslam_vo.Settings() if a.engine == 'cuvslam' else Settings()
    for kv in a.set:
        k, v = kv.split('=', 1)
        cur = getattr(st, k)
        setattr(st, k, eval(v) if isinstance(cur, tuple) else bool(float(v)) if isinstance(cur, bool)
                else type(cur)(float(v)))
    vo = cuvslam_vo.CuVSLAM(rect.K, rect.baseline, rect.size, st) if a.engine == 'cuvslam' else StereoVO(rect.K, rect.baseline, st)
    exp = {} if a.no_photometric else read_settings(frames_dir)
    photo = Photometric() if exp else None
    level = Leveler() if not exp and not a.no_photometric and not a.no_level else None
    if photo:
        print(f'photometric: frames scaled by the logged exposure x gain ({len(set(exp.values()))} settings)', flush=True)
    rows, t0, lost = [], time.time(), 0
    for seq, t, L, R in read_frames(frames_dir, start=row0, count=s1 - s0 + 1):
        if (seq - s0) % a.step:
            continue
        if photo and seq in exp:
            L, R = photo(L, *exp[seq], other=R)
        elif level:
            L, R = level(L, R)
        f = vo.process(*rect(L, R))
        lost += not f.ok
        rows.append((seq, t, f))
        if len(rows) % 500 == 0:
            p = f.T_world_cam[:3, 3]
            print(f'  frame {seq}: {len(rows)} done, {len(rows) / (time.time() - t0):.1f}/s, inliers {f.inliers}, '
                  f'position {p.round(3).tolist()} m', flush=True)
    if not rows or rows[0][0] != s0:
        sys.exit(f'frames {s0}..{s1} not found in {frames_dir} (first seq {first_row_seq})')
    n_kf = sum(f.keyframe for _, _, f in rows)
    out = folder / f'vo_{run}{a.tag}.json'
    save_trajectory(out, rows, dict(run=run, folder=str(folder), frames_dir=str(frames_dir), seqs=[s0, s1], step=a.step,
                                    calibration=a.calib, calibration_created=cal.get('created'),
                                    engine=a.engine, R1=cal['rectification']['R1'], settings=st.__dict__, marks=marks,
                                    seconds=round(time.time() - t0, 1), photometric=bool(photo), leveled=bool(level)))
    print(f'{len(rows)} frames ({s0}..{s1}) in {time.time() - t0:.0f} s, {n_kf} keyframes, {lost} lost; wrote {out}')
    if a.engine == 'cuvslam':
        ms = np.array(vo.ms[50:] or vo.ms)
        print(f'cuVSLAM call: median {np.median(ms):.1f} ms, 99 % under {np.percentile(ms, 99):.1f} ms, longest {ms.max():.1f} ms')


if __name__ == '__main__':
    main()
