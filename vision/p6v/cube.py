"""Marker cube: one ArUco marker centred on each of five faces of a cube on the tool axis.

Cube frame `target`: origin at the cube centre, axes parallel to the holder frame
(pneumatic_gripper_link): +z points back toward the holder (mount face, no marker),
-z is the tip face. Marker corners follow OpenCV order (top-left, top-right, bottom-right,
bottom-left) as seen from outside the face. Units: metres.
"""
import json
from dataclasses import asdict, dataclass, field
from pathlib import Path

import cv2
import numpy as np

# Face normal -> 'up' direction of the printed marker as seen from outside.
FACES = {
    '+x': ((1, 0, 0), (0, 0, 1)),
    '-x': ((-1, 0, 0), (0, 0, 1)),
    '+y': ((0, 1, 0), (0, 0, 1)),
    '-y': ((0, -1, 0), (0, 0, 1)),
    'tip': ((0, 0, -1), (1, 0, 0)),
}


@dataclass
class CubeSpec:
    edge_m: float = 0.050
    marker_m: float = 0.040
    dictionary: str = 'DICT_4X4_50'
    ids: dict = field(default_factory=lambda: {'+x': 0, '-x': 1, '+y': 2, '-y': 3, 'tip': 4})
    # Nominal cube centre in the holder frame (from vision/cad/marker_cube_mount.scad); the true
    # target->flange transform comes from registration (plan Step 4), not from this number.
    centre_in_holder_m: tuple = (0.0, 0.0, -0.0784)
    verified: bool = False   # True once the printed marker size was measured
    # Measured corner positions {marker id: 4 x 3 m, cube frame} from tools/calibrate_cube.py; None = as drawn.
    # The labels were stuck on by hand (found 2026-12-13: up to 0.45 mm and 0.7 deg off the face centre).
    measured_corners_m: dict = None

    @classmethod
    def load(cls, path):
        d = json.loads(Path(path).read_text())
        return cls(**{k: (tuple(v) if k == 'centre_in_holder_m' else v) for k, v in d.items() if k in cls.__dataclass_fields__})

    def save(self, path):
        Path(path).write_text(json.dumps(asdict(self), indent=2) + '\n')

    def dictionary_obj(self):
        return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, self.dictionary))

    def corners(self):
        """{marker id: (4,3) corner positions in the cube frame}, OpenCV corner order; measured if known."""
        if self.measured_corners_m:
            return {int(i): np.array(c, float) for i, c in self.measured_corners_m.items()}
        return self.nominal_corners()

    def nominal_corners(self):
        out = {}
        h = self.marker_m / 2
        for face, (n, up) in FACES.items():
            n, u = np.array(n, float), np.array(up, float)
            r = np.cross(u, n)                   # screen-right as seen from outside: r x u = n
            c = n * self.edge_m / 2
            out[self.ids[face]] = np.array([c + h * (-r + u), c + h * (r + u), c + h * (r - u), c + h * (-r - u)])
        return out


def _bilinear(img, x, y):
    h, w = img.shape
    x = np.clip(x, 0, w - 1.001)
    y = np.clip(y, 0, h - 1.001)
    x0, y0 = np.floor(x).astype(int), np.floor(y).astype(int)
    fx, fy = x - x0, y - y0
    return ((img[y0, x0] * (1 - fx) + img[y0, x0 + 1] * fx) * (1 - fy)
            + (img[y0 + 1, x0] * (1 - fx) + img[y0 + 1, x0 + 1] * fx) * fy)


# Smoothing of the brightness slope across an edge: Gaussian, 0.5 px sigma, in refine_edges' 0.25 px steps.
SLOPE_KERNEL = np.exp(-0.5 * (np.arange(-8, 9) * 0.25 / 0.5) ** 2)
SLOPE_KERNEL /= SLOPE_KERNEL.sum()


def refine_edges(gray, quad, search_px=3.0, n_samples=16, keep=(0.15, 0.85)):
    """Corners from straight-line fits to the marker's four outer edges.

    Along each side, profiles across the edge find the sub-pixel position of the steepest dark-inside to
    bright-outside step; a line through those points per side, and adjacent lines intersect at the corners.
    The polarity keeps it off the label's outer edge (bright to background), which a corner window
    (CORNER_REFINE_SUBPIX) snaps to once the white rim is only a few pixels wide (~0.7 m and beyond).
    The slope is smoothed (SLOPE_KERNEL) before its peak is taken: interpolated between pixels it is flat within each
    pixel, so without that the "steepest" place was a tie that rounding decided (2026-12-13: moving the start by
    1e-7 px moved 1 marker in 6 by over 0.01 px; a still cube now scatters 0.013 mm instead of 0.03-0.08).
    Returns None if an edge is not found cleanly."""
    q = np.asarray(quad, float)
    # Work on a crop around the marker (blurring the whole frame per marker was most of the time).
    reach = len(SLOPE_KERNEL) // 2 * 0.25
    pad = int(search_px + reach) + 4
    h, w = gray.shape
    x0, y0 = max(int(q[:, 0].min()) - pad, 0), max(int(q[:, 1].min()) - pad, 0)
    x1, y1 = min(int(q[:, 0].max()) + pad + 2, w), min(int(q[:, 1].max()) + pad + 2, h)
    g = cv2.GaussianBlur(gray[y0:y1, x0:x1], (0, 0), 0.7).astype(np.float32)
    q = q - [x0, y0]
    centre = q.mean(0)
    offs = np.arange(-search_px - reach, search_px + reach + 1e-9, 0.25)
    lines = []
    for k in range(4):
        a, b = q[k], q[(k + 1) % 4]
        t = (b - a) / np.linalg.norm(b - a)
        n = np.array([t[1], -t[0]])
        if (a + b) / 2 @ n - centre @ n < 0:
            n = -n                                              # outward
        pts = []
        base = a + np.linspace(keep[0], keep[1], n_samples)[:, None] * (b - a)
        profs = _bilinear(g, base[:, :1] + offs * n[0], base[:, 1:] + offs * n[1])   # (n_samples, len(offs))
        for p, prof in zip(base, profs):
            d = np.convolve(np.diff(prof), SLOPE_KERNEL, 'valid')   # outward slope: + for dark -> bright
            # Nearest strong dark->bright step to the first estimate, not the strongest: where the label's
            # white rim is thin or shaded, a brighter neighbouring face a pixel or two further out wins otherwise.
            peaks = [j for j in range(1, len(d) - 1) if d[j] >= d[j - 1] and d[j] >= d[j + 1] and d[j] > 4]
            if not peaks:
                continue
            strong = max(d[j] for j in peaks)
            mid = (len(d) - 1) / 2
            i = min((j for j in peaks if d[j] >= 0.4 * strong), key=lambda j: abs(j - mid))
            den = d[i - 1] - 2 * d[i] + d[i + 1]
            sub = 0.5 * (d[i - 1] - d[i + 1]) / den if den < 0 else 0.0
            o = -search_px + 0.125 + (i + sub) * 0.25
            pts.append(p + o * n)
        if len(pts) < n_samples // 2:
            return None
        P = np.array(pts)
        m = P.mean(0)
        _, _, vt = np.linalg.svd(P - m)
        lines.append((m, vt[0]))
    out = []
    for k in range(4):                                          # corner k = side k-1 x side k
        (m1, d1), (m2, d2) = lines[k - 1], lines[k]
        A = np.array([d1, -d2]).T
        if abs(np.linalg.det(A)) < 1e-6:
            return None
        u = np.linalg.solve(A, m2 - m1)
        out.append(m1 + u[0] * d1)
    out = np.array(out)
    return out + [x0, y0] if np.abs(out - q).max() < search_px + 1 else None


def detect(spec, gray, refine='edges'):
    """{id: (4,2) pixel corners} for the cube's markers.  refine='edges' (default): line fits to the
    marker edges (refine_edges), falling back to OpenCV's corner refinement for a marker whose edges
    do not fit; 'subpix': OpenCV only.  Ids seen twice in one image are dropped.

    The line fits start from the marker's plain outline, not from OpenCV's refined corners: those can sit
    4 px off, on the label's outer corner, which is right at the limit refine_edges accepts (2026-12-13: one
    corner flipped between the two answers frame to frame and a still cube scattered 0.37 mm)."""
    if refine == 'edges':
        out, missed = {}, []
        for i, c in _find(spec, gray, cv2.aruco.CORNER_REFINE_NONE).items():
            r = refine_edges(gray, c)
            if r is None:
                missed.append(i)
            else:
                out[i] = r
        if missed:
            sub = _find(spec, gray, cv2.aruco.CORNER_REFINE_SUBPIX)
            for i in missed:
                if i in sub:
                    r = refine_edges(gray, sub[i])
                    out[i] = sub[i] if r is None else r
        return dict(sorted(out.items()))
    return _find(spec, gray, cv2.aruco.CORNER_REFINE_SUBPIX)


def _find(spec, gray, method):
    """{id: (4,2) corners} of the cube's markers with OpenCV's own corner method."""
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = method
    # Detect with the 250-marker superset of the same 4x4 family (ids < 50 are the same codes), so that
    # markers of a ChArUco board in view (DICT_4X4_250) are seen and can veto look-alikes: the board's
    # ids 0-4 decode as cube markers, but always have other markers right next to them.
    family = spec.dictionary.rsplit('_', 1)[0]
    big = getattr(cv2.aruco, family + '_250', None) if family in ('DICT_4X4', 'DICT_5X5', 'DICT_6X6') else None
    d = cv2.aruco.getPredefinedDictionary(big) if big is not None else spec.dictionary_obj()
    corners, ids, _ = cv2.aruco.ArucoDetector(d, params).detectMarkers(gray)
    wanted = set(spec.ids.values())
    if ids is None:
        return {}
    ids = [int(i) for i in ids.ravel()]
    quads = [c.reshape(4, 2).astype(float) for c in corners]
    foreign = [q for q, i in zip(quads, ids) if i not in wanted]
    cand = []
    for c, i in zip(quads, ids):
        if i not in wanted:
            continue
        side = np.linalg.norm(c[1] - c[0])

        def neighbour(f):
            # A smaller one centred inside this marker is a misreading of its own pattern (id 190 inside id 3).
            d = np.linalg.norm(f.mean(0) - c.mean(0))
            return d < 2.5 * side and not (d < 0.5 * side and np.linalg.norm(f[1] - f[0]) < 0.7 * side)
        if any(map(neighbour, foreign)):
            continue                                            # part of a board, not the cube
        cand.append((c, i))
    kept = [i for _, i in cand]
    out = {}
    for c, i in cand:
        if kept.count(i) > 1:                                   # still ambiguous: drop that id
            continue
        out[i] = c
    return out


def marker_sheet(spec, dpi=600, label_m=0.046):
    """Printable sheet: five labels of label_m with the marker centred, cut marks and ids."""
    ppm = dpi / 0.0254
    lab = int(round(label_m * ppm))
    mk = int(round(spec.marker_m * ppm))
    gap = int(round(0.008 * ppm))
    cols, rows = 3, 2
    W, H = cols * lab + (cols + 1) * gap, rows * lab + (rows + 1) * gap + int(0.012 * ppm)
    sheet = np.full((H, W), 255, np.uint8)
    d = spec.dictionary_obj()
    for k, (face, mid) in enumerate(spec.ids.items()):
        r, c = divmod(k, cols)
        x0, y0 = gap + c * (lab + gap), gap + r * (lab + gap)
        cv2.rectangle(sheet, (x0, y0), (x0 + lab - 1, y0 + lab - 1), 180, 1)      # cut line
        m = cv2.aruco.generateImageMarker(d, mid, mk)
        off = (lab - mk) // 2
        sheet[y0 + off:y0 + off + mk, x0 + off:x0 + off + mk] = m
        cv2.putText(sheet, f'{face} id{mid}', (x0 + 4, y0 + lab - 6), cv2.FONT_HERSHEY_SIMPLEX, dpi / 600 * .9, 120, 2)
    note = (f'{spec.dictionary}, marker {spec.marker_m * 1000:.1f} mm, label {label_m * 1000:.1f} mm at {dpi} dpi. '
            'Print at 100 % and measure a marker before use.')
    cv2.putText(sheet, note, (gap, H - int(0.004 * ppm)), cv2.FONT_HERSHEY_SIMPLEX, dpi / 600 * .9, 0, 2)
    return sheet
