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

    @classmethod
    def load(cls, path):
        d = json.loads(Path(path).read_text())
        return cls(**{k: (tuple(v) if k == 'centre_in_holder_m' else v) for k, v in d.items() if k in cls.__dataclass_fields__})

    def save(self, path):
        Path(path).write_text(json.dumps(asdict(self), indent=2) + '\n')

    def dictionary_obj(self):
        return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, self.dictionary))

    def corners(self):
        """{marker id: (4,3) corner positions in the cube frame}, OpenCV corner order."""
        out = {}
        h = self.marker_m / 2
        for face, (n, up) in FACES.items():
            n, u = np.array(n, float), np.array(up, float)
            r = np.cross(u, n)                   # screen-right as seen from outside: r x u = n
            c = n * self.edge_m / 2
            out[self.ids[face]] = np.array([c + h * (-r + u), c + h * (r + u), c + h * (r - u), c + h * (-r - u)])
        return out


def detect(spec, gray):
    """{id: (4,2) pixel corners} for the cube's markers, sub-pixel refined."""
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    det = cv2.aruco.ArucoDetector(spec.dictionary_obj(), params)
    corners, ids, _ = det.detectMarkers(gray)
    wanted = set(spec.ids.values())
    if ids is None:
        return {}
    return {int(i): c.reshape(4, 2).astype(float) for c, i in zip(corners, ids.ravel()) if int(i) in wanted}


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
