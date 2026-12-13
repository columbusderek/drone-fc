"""Marker cube: geometry, and that each face's printed marker is detected with the corner order the
cube config claims (an order or orientation error shows up as ~100 px, not ~0.5 px)."""
import sys, unittest
from pathlib import Path
from unittest import mock
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import cv2
import numpy as np
from p6v import cube, geom
from p6v.cube import FACES, CubeSpec, detect, marker_sheet

S = CubeSpec()
K = np.array([[900., 0, 640], [0, 900, 400], [0, 0, 1]])


class Cube(unittest.TestCase):
    def test_corners_lie_on_their_faces(self):
        C = S.corners()
        self.assertEqual(len(C), 5)
        for face, (n, _) in FACES.items():
            c = C[S.ids[face]]
            self.assertTrue(np.allclose(c @ np.array(n, float), S.edge_m / 2))
            self.assertAlmostEqual(np.linalg.norm(c[1] - c[0]), S.marker_m)
            self.assertAlmostEqual(np.linalg.norm(c[2] - c[1]), S.marker_m)

    def test_detected_corner_order_matches_config(self):
        for face, (n, up) in FACES.items():
            n, u = np.array(n, float), np.array(up, float)
            z, y = -n, -u
            T_cam_cube = geom.inv(geom.make_T(np.c_[np.cross(y, z), y, z], n * 0.4))
            mid = S.ids[face]
            px = geom.project(K, np.zeros(5), T_cam_cube, S.corners()[mid])
            m = cv2.copyMakeBorder(cv2.aruco.generateImageMarker(S.dictionary_obj(), mid, 200), 50, 50, 50, 50,
                                   cv2.BORDER_CONSTANT, value=255)
            Hm = cv2.getPerspectiveTransform(np.float32([[50, 50], [250, 50], [250, 250], [50, 250]]), np.float32(px))
            d = detect(S, cv2.warpPerspective(m, Hm, (1280, 800), borderValue=128))
            self.assertIn(mid, d, face)
            self.assertLess(np.abs(d[mid] - px).max(), 1.0, face)

    def test_bad_opencv_corner_does_not_reach_the_result(self):
        """2026-12-13: OpenCV's refined corner sat 4 px off, on the label's rim, in some frames."""
        m = cv2.copyMakeBorder(cv2.aruco.generateImageMarker(S.dictionary_obj(), 1, 200), 50, 50, 50, 50,
                               cv2.BORDER_CONSTANT, value=255)
        true = np.float32([[600, 400], [672, 412], [676, 452], [598, 441]])
        Hm = cv2.getPerspectiveTransform(np.float32([[50, 50], [250, 50], [250, 250], [50, 250]]), true)
        img = cv2.warpPerspective(m, Hm, (1280, 800), borderValue=128)
        find = cube._find

        def bad(spec, gray, method):
            d = find(spec, gray, method)
            if method == cv2.aruco.CORNER_REFINE_SUBPIX:
                d = {i: c + np.array([[0, 0], [0, 0], [4.2, 4.2], [0, 0]]) for i, c in d.items()}
            return d
        with mock.patch.object(cube, '_find', bad):
            self.assertLess(np.abs(detect(S, img)[1] - true).max(), 1.0)

    def test_marker_sheet(self):
        img = marker_sheet(S, 300)
        self.assertGreater(img.shape[1], img.shape[0])


if __name__ == '__main__':
    unittest.main()
