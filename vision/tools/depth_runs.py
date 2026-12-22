#!/usr/bin/env python3
"""Stereo depth over VO recordings: how much of the picture gets a distance, and how right it is, against light and
motion (2026-12-17, obstacle avoidance).  Runs on the Jetson; nothing uses the camera.

    python3 tools/depth_runs.py ~/parol6/data/vo_<...> --run A --run B [--every 20] [--out depth_runs.json]

Per sampled frame: known = share of pixels with a depth (the part outside the right eye's view included, the same for
every run), hole = share of a 8 x 5 grid's cells with under 20 % known (a gap an obstacle could hide in), motion =
image shift to the previous frame (half-size px), exposure and gain from frames.csv.  Where the board is seen by both
eyes, the depth on it against the plane of its own corners in the same frame (no arm needed).
Recordings are half size and are enlarged to the calibrated size first; the stops' full-size pictures are run both ways
to show what that costs.
"""
import argparse
import csv
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from p6v import depth, geom  # noqa: E402
from p6v.board import BoardSpec, Detector  # noqa: E402
from p6v.exposure import MotionMeter  # noqa: E402

ROOT = Path(__file__).resolve().parents[1]


def known_and_holes(z, rows=5, cols=8):
    k = z > 0
    cells = [c.mean() for r in np.array_split(k, rows, 0) for c in np.array_split(r, cols, 1)]
    return float(k.mean()), float(np.mean(np.array(cells) < .2))


def on_board(sd, spec, T_left_board, z, inset=.004):
    """Like depth.board_check, but for a board only partly in view."""
    T = sd.T_rect_left @ T_left_board
    w, h = spec.size_m()
    c = geom.apply(T, [[inset, inset, 0], [w - inset, inset, 0], [w - inset, h - inset, 0], [inset, h - inset, 0]])
    if c[:, 2].min() < .05:
        return None
    px = c @ sd.K.T
    px = px[:, :2] / px[:, 2:]
    mask = np.zeros(z.shape, np.uint8)
    cv2.fillConvexPoly(mask, np.round(px).astype(np.int32), 1)
    v, u = np.nonzero(mask)
    if len(u) < 2000:
        return None
    ray = np.c_[(u - sd.K[0, 2]) / sd.K[0, 0], (v - sd.K[1, 2]) / sd.K[1, 1], np.ones(len(u))]
    n = T[:3, 2]
    true, got = (n @ T[:3, 3]) / (ray @ n), z[v, u]
    both = u > sd.fb / true + 5
    true, got = true[both], got[both]
    ok = got > 0
    if ok.sum() < 500:
        return None
    e = (got - true)[ok]
    e_px = e / sd.predicted_error(true[ok], 1.0)
    good = np.abs(e_px) < 2
    return dict(distance_m=float(np.median(true)), known=float(ok.mean()), wrong=float(1 - good.mean()),
                bias_mm=float(1000 * np.median(e)), rms_mm=float(1000 * np.sqrt(np.mean(e[good] ** 2))),
                predicted_mm=float(1000 * sd.predicted_error(np.median(true))))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder', type=Path)
    ap.add_argument('--run', action='append', required=True)
    ap.add_argument('--every', type=int, default=20)
    ap.add_argument('--board-every', type=int, default=3, help='look for the board in every Nth sampled frame')
    ap.add_argument('--out', default='depth_runs.json')
    a = ap.parse_args()
    folder = a.folder.expanduser()
    cal = json.loads((ROOT / 'configs' / 'stereo_calibration.json').read_text())
    spec = BoardSpec.load(str(ROOT / 'configs' / 'board.json'))
    sd, det = depth.StereoDepth(cal), Detector(spec)
    up = lambda x: cv2.resize(x, sd.full, interpolation=cv2.INTER_CUBIC)

    def board(L, R, z):
        b = depth.board_plane(cal, spec, det.detect(L), det.detect(R))
        return None if b is None else on_board(sd, spec, b[0], z)

    marks = [json.loads(l) for l in open(folder / 'marks.jsonl') if l.strip()]
    out = {}
    for run in a.run:
        d, t0 = folder / run, time.time()
        rec = json.loads((d / 'record.json').read_text())
        h, w = rec['height'], rec['width']
        rows = list(csv.DictReader(open(d / 'frames.csv', newline='')))
        frame_of = {m['index']: m['frame'] for m in marks if m['meta'].get('run') == run}
        stops = [frame_of[k] for k in sorted(frame_of)]
        frames, size = [], 2 * h * w
        with open(d / 'frames.bin', 'rb') as f:
            def pair(i):
                f.seek(i * size)
                b = np.frombuffer(f.read(size), np.uint8)
                return b[:size // 2].reshape(h, w), b[size // 2:].reshape(h, w)
            for n, i in enumerate(range(1, len(rows), a.every)):
                r, seq = rows[i], int(rows[i]['seq'])
                if not stops[0] <= seq <= stops[-1]:
                    continue
                meter = MotionMeter(hold=1)
                meter.update(pair(i - 1)[0])
                L, R = pair(i)
                motion = meter.update(L)
                Lu, Ru = up(L), up(R)
                z, _ = sd.run(Lu, Ru)
                known, hole = known_and_holes(z)
                k = int(np.searchsorted(stops, seq, 'right')) - 1
                frames.append(dict(seq=seq, leg=min(k, len(stops) - 2), motion_px=round(motion, 2),
                                   exposure_ms=float(r['exposure']) / 71.8, gain=int(r['gain']),
                                   mean=float(L[::4, ::4].mean()), known=known, hole=hole,
                                   median_m=float(np.median(z[z > 0])) if (z > 0).any() else 0.0,
                                   board=board(Lu, Ru, z) if n % a.board_every == 0 else None))
        stills = []
        for k in sorted(frame_of):
            L, R = [cv2.imread(str(d / f'mark_{k:02d}_{e}.png'), 0) for e in ('left', 'right')]
            half = [up(cv2.resize(x, (w, h), interpolation=cv2.INTER_AREA)) for x in (L, R)]
            z, zh = sd.run(L, R)[0], sd.run(*half)[0]
            both = (z > 0) & (zh > 0)
            T = depth.board_plane(cal, spec, det.detect(L), det.detect(R))
            stills.append(dict(index=k, full=known_and_holes(z), half=known_and_holes(zh),
                               diff_mm=float(1000 * np.median(np.abs(z - zh)[both])),
                               board_full=T and on_board(sd, spec, T[0], z), board_half=T and on_board(sd, spec, T[0], zh)))
        out[run] = dict(frames=frames, stills=stills)
        print(f'{run}: {len(frames)} frames, {len(stills)} stills in {time.time() - t0:.0f} s', flush=True)
    (folder / a.out).write_text(json.dumps(out))
    print('wrote', folder / a.out)


if __name__ == '__main__':
    main()
