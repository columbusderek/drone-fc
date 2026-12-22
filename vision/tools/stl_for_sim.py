"""Convert OpenSCAD STLs (ASCII, mm) to binary STLs in metres for the PyBullet simulator.

  python vision/tools/stl_for_sim.py in_mm.stl out_m.stl [more pairs ...]

PyBullet cannot read OpenSCAD's ASCII STL, and the simulator's sensor-housing check loads
meshes without a scale, so the sim copies must be binary and already in metres.
"""
import struct
import sys

import numpy as np


def load(path):
    data = open(path, 'rb').read()
    if data[:5] == b'solid' and b'facet' in data[:400]:
        v = [list(map(float, ln.split()[1:4])) for ln in data.decode(errors='ignore').splitlines()
             if ln.strip().startswith('vertex')]
        return np.array(v, float).reshape(-1, 3, 3)
    n = struct.unpack('<I', data[80:84])[0]
    a = np.frombuffer(data[84:84 + n * 50], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    return a['v'].reshape(-1, 3, 3).astype(float)


def save_binary(path, tris, header=b'p6v stl_for_sim (metres)'):
    t = np.asarray(tris, np.float32)
    nrm = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
    nrm /= np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-20)
    rec = np.zeros(len(t), dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
    rec['n'] = nrm
    rec['v'] = t.reshape(-1, 9)
    with open(path, 'wb') as f:
        f.write(header.ljust(80, b' ')[:80])
        f.write(struct.pack('<I', len(t)))
        f.write(rec.tobytes())


def main(args):
    if len(args) < 2 or len(args) % 2:
        raise SystemExit(__doc__)
    for src, dst in zip(args[::2], args[1::2]):
        tris = load(src) / 1000.0
        save_binary(dst, tris)
        lo, hi = tris.reshape(-1, 3).min(0), tris.reshape(-1, 3).max(0)
        print(f'{src} -> {dst}: {len(tris)} triangles, bbox {lo.round(4)} .. {hi.round(4)} m')


if __name__ == '__main__':
    main(sys.argv[1:])
