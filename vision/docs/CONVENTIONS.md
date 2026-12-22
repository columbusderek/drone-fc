# Conventions (plan Step 0)

- **Units:** SI inside code and files (metres, radians, seconds). Degrees and millimetres only in UI text and reports.
- **Transforms:** `T_a_b` is a 4x4 homogeneous matrix that maps a point in frame `b` into frame `a`: `p_a = T_a_b @ p_b`; so `T_a_c = T_a_b @ T_b_c`. Stored in JSON as nested lists, row-major.
- **Frames:** `world` (rig/bench), `base` (arm base), `flange`, `target` (marker cube), `board` (calibration board), `cam_left`, `cam_right`, `imu`, `body` (drone).
- **Camera frame:** OpenCV: x right, y down, z forward along the optical axis. Pixel centres at integer coordinates; (0, 0) is the centre of the top-left pixel.
- **Board frame:** OpenCV ChArUco: origin at the outer top-left chessboard corner, x along columns, y along rows, z into the board.
- **Stereo:** `T_right_left` maps left-camera points into the right camera (OpenCV `stereoCalibrate` R, T). Baseline = |t|.
- **Lens model:** OpenCV pinhole + 5-term distortion (k1, k2, p1, p2, k3) unless a file says otherwise.
- **Calibration file:** `p6v.stereo_calibration/1` JSON: `image_size`, `board`, `left/right {K, dist}`, `T_right_left`, `baseline_m`, `rectification {R1, R2, P1, P2, Q, roi_*}`, `essential`, `fundamental`, `report`, `views_used`, `created`.
- **Arm joint angles** (from `parol6-generic/host/`): `phi` = firmware-zero degrees, see parol6-generic/docs/MOVE_JOINTS_SPEC.md; converted to model q by `parol6-generic/host/fw_collision_limits.py`.
