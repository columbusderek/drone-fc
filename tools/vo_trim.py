"""Cut a VO recording down to one span of frames (plan Step 8), in place, keeping marks and pictures.

    python3 tools/vo_trim.py ~/parol6/data/vo_<...> --first SEQ --last SEQ [--yes]

The recorder runs the whole session (homing, ready, waiting); only the route matters. Keeps frame seqs first..last
(seq numbers unchanged, so marks.jsonl still points at the right frames), writes them to frames.bin.new /
frames.csv.new, checks the new files (size, every seq in order, first and last pairs byte-identical to the
originals), then replaces the originals. marks.jsonl and the mark pictures are not touched; marks outside the span
keep their pictures but have no frames. record.json gains 'trimmed' (span, original count, date). Without --yes it
only prints what it would do.
"""
import argparse
import csv
import json
import os
import sys
import time
from pathlib import Path


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('folder')
    ap.add_argument('--first', type=int, required=True)
    ap.add_argument('--last', type=int, required=True)
    ap.add_argument('--yes', action='store_true', help='really replace the files')
    a = ap.parse_args()
    d = Path(a.folder)
    rec = json.loads((d / 'record.json').read_text())
    pair = 2 * rec['height'] * rec['width']
    with open(d / 'frames.csv', newline='') as f:
        rows = list(csv.DictReader(f))
    seqs = [int(r['seq']) for r in rows]
    if (d / 'frames.bin').stat().st_size != pair * len(rows):
        sys.exit('frames.bin does not match frames.csv; not trimming')
    keep = [i for i, s in enumerate(seqs) if a.first <= s <= a.last]
    if not keep:
        sys.exit('no frames in that span')
    i0, i1 = keep[0], keep[-1]
    marks = [json.loads(l) for l in open(d / 'marks.jsonl') if l.strip()]
    inside = [m['index'] for m in marks if a.first <= m['frame'] <= a.last]
    outside = [(m['index'], m['frame']) for m in marks if not a.first <= m['frame'] <= a.last]
    gb = lambda n: n * pair / 1e9
    print(f'{d.name}: keep seq {seqs[i0]}..{seqs[i1]} ({i1 - i0 + 1} of {len(rows)} pairs, {gb(i1 - i0 + 1):.1f} GB; '
          f'frees {gb(len(rows) - (i1 - i0 + 1)):.1f} GB); marks inside {inside}; outside (pictures only) {outside}')
    if not a.yes:
        print('dry run: add --yes to trim')
        return
    with open(d / 'frames.bin', 'rb') as src, open(d / 'frames.bin.new', 'wb') as dst:
        src.seek(pair * i0)
        left = (i1 - i0 + 1) * pair
        while left:
            buf = src.read(min(left, 64 * pair))
            if not buf:
                sys.exit('frames.bin ended early; originals kept')
            dst.write(buf)
            left -= len(buf)
    with open(d / 'frames.csv.new', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows[i0:i1 + 1])
    # check before replacing
    n = i1 - i0 + 1
    assert (d / 'frames.bin.new').stat().st_size == n * pair
    with open(d / 'frames.csv.new', newline='') as f:
        new_seqs = [int(r['seq']) for r in csv.DictReader(f)]
    assert new_seqs == seqs[i0:i1 + 1]
    with open(d / 'frames.bin', 'rb') as o, open(d / 'frames.bin.new', 'rb') as t:
        for k in (0, n - 1):
            o.seek((i0 + k) * pair); t.seek(k * pair)
            assert o.read(pair) == t.read(pair), f'pair {k} differs'
    os.replace(d / 'frames.bin.new', d / 'frames.bin')
    os.replace(d / 'frames.csv.new', d / 'frames.csv')
    rec['trimmed'] = dict(first_seq=seqs[i0], last_seq=seqs[i1], original_pairs=len(rows),
                          when=time.strftime('%Y-%m-%d %H:%M'),
                          note='frames.csv rows = frames.bin pairs; seq numbers are the original ones')
    (d / 'record.json').write_text(json.dumps(rec, indent=1))
    print(f'trimmed: {n} pairs kept')


if __name__ == '__main__':
    main()
