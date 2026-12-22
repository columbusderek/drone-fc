# vision/ — stereo calibration tools (plan Steps 0–1, ready for Step 3)

Python prototype layer of the PAROL6 → drone vision stack (plan: https://claude.ai/artifact/K25BQRCGFXitFj7pCeSkas).
Conventions: `docs/CONVENTIONS.md` in this folder. Everything here runs today without hardware, on
synthetic images rendered from a known rig, and runs unchanged on the Jetson once the B0266 pair arrives.

| Tool | Does |
|---|---|
| `tools/identify_board.py photo.png --write configs/board.json --square-mm S` | Finds the ArUco dictionary and grid of a ChArUco board from a photo; writes the board config. Square size comes from the board itself (AndyMark prints its specs on it) or calipers. |
| `tools/calib_capture.py --camera ... --out data/calib_YYYY-MM-DD` | Live capture with guidance: corners per eye, common corners, coverage, "hold still" / "move to a new pose", auto-save of still, novel views (`space` saves, `a` toggles auto, `q` finishes and calibrates). `--headless` for ssh, `--synthetic` for a dry run. |
| `tools/stereo_calibrate.py data/calib_...` | Mono + stereo calibration, outlier-view rejection, rectification, REQ-A4 report (reprojection ≤ 0.3 px, rectified epipolar ≤ 0.5 px p95, known distance within 0.2 % at 0.5–1 m, coverage ≥ 70 %). Writes `stereo_calibration.json`; exit code 0 only if all pass. |
| `tools/synth_dataset.py data/synth --views 30` | Step 1 harness: renders a synthetic stereo dataset with `truth.json`; `stereo_calibrate.py` then prints a truth check. |
| `tools/make_board.py configs/board_print_letter.json board.png` | Print-at-scale backup board. |
| `tools/make_cube_markers.py cube_markers.png` | Print sheet of the five marker-cube labels (design: `parol6-generic/docs/MARKER_CUBE.md`, CAD: `cad/marker_cube_mount.scad`). |
| `tools/track_cube.py` | Live marker-cube pose from the stereo head (Step 4): both eyes, triangulated + refined pose, residual, static repeatability (`s`, or `--static N`), JSON-lines log. Jetson monitor: `~/parol6/drone-fc/run_track_cube.sh`; ssh: `--headless`. Uses only markers seen by both eyes; one-eye poses refused unless `--allow-mono`. Keep the ChArUco board out of view (look-alikes are rejected, but cost time). First result 2026-12-06: 0.029 mm 3D 1-sigma static at 0.52 m. |
| `tools/capture_station.py` | Capture station for the registration route (Step 4), on the Jetson: `~/parol6/drone-fc/run_capture_station.sh`. Owns the camera while it runs (close the viewer / tracker first). The PC asks it over TCP 50660 for a static capture (N frames, default 30); it returns the averaged cube pose and scatter (refused if 3D scatter > 0.2 mm, i.e. the arm was not still) and saves `capture_NN.json` (per-frame poses, per-marker mean corner pixels per eye) and one raw frame pair to `~/parol6/data/register_<date>_<time>/`. PC side: `parol6-generic/host/capture_client.py ping`, and the arm session commands `capture` / `register`. |
| `core/` + `tools/compare_core.py FOLDERS` | C++ core (geometry, marker finding, cube pose; OpenCV only). Build: `cmake -S core -B core/build && cmake --build core/build -j`, test: `core/build/test_core` (the run scripts build it). `track_cube` and `capture_station` use it when built (`--engine python` for the old one). `compare_core.py` runs both versions over saved picture pairs and fails over 0.01 mm: run it after any change to `p6v/cube.py`, `p6v/track.py` or `core/`. |
| `p6v/depth.py` + `tools/depth_view.py` | Stereo depth (Step 7; Jetson only: VPI + CUDA). Live page with the left picture and depth, and the accuracy check against a flat ChArUco board held still at several distances: `run_depth_view.bat` on the PC, or `run_depth_view.sh`. `--folder DIR` checks saved pairs, `--speed N` times N live frames, `--board configs/depth_target_letter.json` for the printed 0.8-2 m target (`cad/depth_target_letter_print.pdf`). |
| `tools/focus_view.py` | Lens focusing: live view of both eyes, focus score per eye (Laplacian variance in a centre box) with peak hold and a %-of-peak bar, 1:1 centre crops, clipping warning, exposure control. On the Jetson's monitor: `~/parol6/drone-fc/run_focus_view.sh` from a terminal on its desktop (keys `r` reset peaks, `[` `]` exposure, `1` `2` `3` ROI size, `q` quit). From the PC instead: `run_focus_view.bat` (opens http://192.168.1.98:8080). `--demo` runs without cameras. |

Library `p6v/`: `track` (stereo cube pose), `cube` (cube model, marker detection with edge-line corners), `focus` (focus score, live-view layout), `geom` (poses, projection, triangulation), `board` (ChArUco spec, detection, rendering),
`synth` (ray-cast stereo renderer with lens distortion), `calib` (calibration + metrics), `capture` (sources, guidance).

## Status (2026-11-27)

- 14 tests pass (`python -m unittest discover -s tests -t .`), including an end-to-end synthetic run:
  reprojection 0.08 px, epipolar p95 0.12 px, known distance 0.03 % median; truth: focal within 0.03 %,
  baseline within 0.01 %, rotation within 0.004°.
- `configs/board.json`: AndyMark 15x11 ChArUco, 15 mm squares (measured), 11 mm DICT_4X4_250 markers, verified.
- Real B0266 head calibrated 2026-12-05, all REQ-A4 checks pass: reprojection 0.143 px, epipolar p95 0.245 px, known distance
  median 0.079 % (worst 0.184 %), coverage 100 %; baseline 149.99 mm. Result: `configs/stereo_calibration.json`.

## Setup

PC (Windows): `setup_vision_env.bat` (repo root) makes the conda env `C:\Users\colum\miniforge3\envs\parol6-vision` (Miniforge, conda-forge: python 3.11, numpy, opencv, pyserial), like the sim env; `fetch_wheels.ps1` is an offline fallback;
`run_vision_selftest.bat` renders a synthetic set, calibrates it and runs the tests.

Jetson (JetPack): use the system OpenCV, which has GStreamer (pip wheels do not):
`python3 -c "import cv2; print(cv2.__version__); print('GStreamer' in cv2.getBuildInformation())"` → needs ≥ 4.7 for `cv2.aruco.CharucoDetector`.
JetPack 6.2.1 ships OpenCV 4.8.0 with GStreamer 1.20.3; do not pip-install opencv. Its numpy (1.21) is too old: `pip3 install --user "numpy>=1.24,<2"` (stay below 2, the system cv2 is built against numpy 1.x). Self-test verified there 2026-12-04.

B0266 on the Jetson — brought up 2026-12-05:
1. Driver: Arducam `install_full.sh -m arducam` → package `arducam-nvidia-l4t-kernel 5.15.148-tegra-36.4.4-20250703180510`
   (its own kernel `/boot/arducam/Image`, overlay "Camera ARDUCAM Dual", boot entry `JetsonIO`; kernel hold unchanged).
   The overlay enables both CSI connectors (2-lane each); the HAT shows up on whichever it is plugged into.
2. One device, `/dev/video0` (`arducam-csi2 9-000c`), both eyes side by side in one frame (`--layout side_by_side`).
   Formats: GREY, Y10, Y16 at 2560x800, 2560x720, 1280x400 (Y10/Y16 also 640x200); 5–60 fps (default 50).
3. Source: `--camera /dev/video0`. `CameraSource` opens `/dev/video*` with OpenCV's own V4L2 backend, format GREY,
   no RGB conversion: 2560x800 8-bit grey, 3000 frames in 60 s with no gaps. Do **not** use a GStreamer `v4l2src`
   pipeline: on 2026-12-05 it stalled after ~385 frames (~8 s), hung ~30 s and failed, every run, while
   `v4l2-ctl --stream-mmap` and the V4L2 backend streamed steadily (earlier the same day it had run fine).
4. Controls (`v4l2-ctl -d /dev/video0 -c ...`) take effect **only while a stream is running**; set before streaming they
   read back unchanged. `exposure` (1–65523, default 681) is one control for both eyes; `frame_rate`; `trigger_mode`;
   `horizontal_flip` / `vertical_flip`. A mid-stream exposure step lands on the same frame in both halves.
5. Fix exposure manually for calibration (no auto exposure), and lock the M12 lens focus before calibrating.
6. Left/right: the camera on HAT connector **MIPI RX0 is the left half** of the frame (columns 0–1279), RX1 the right
   half (lens-cover test 2026-12-05). Calibration expects the left half to be the left eye (seen from behind the head,
   looking where the cameras look, the left eye is the +x camera in `vision/cad/stereo_head.scad`). So plug the +x camera
   into RX0 (its cable then crosses under the HAT: ~115 mm of the ~125 mm kit cable), or keep the CAD routing and pass `--swap`.
   Checked in the printed head 2026-12-05: left half = left eye (a near marker cube sits ~200 px further right in the
   left half than in the right, as it should).
8. Orientation: the boards sit upside down in the head, so `CameraSource(rotate=180)` turns each eye's image half a turn
   (each half on its own: rotating the whole frame would swap the eyes). `focus_view.py` and `calib_capture.py` default
   to `--rotate 180`; pass `--rotate 0` for loose cameras.
7. Shutter sync verified 2026-12-05 (phone flashlight toggled in front of both cameras, 50 fps, exposure 300): 16/17
   on/off edges land on the same frame in both halves (the 17th too, one half just under the detection threshold);
   frames caught mid-toggle show the same partial brightness in both halves (e.g. 0.61 / 0.61 of the step), so the
   exposure windows coincide; correlation of frame-to-frame changes 0.999 at lag 0, ~0.07 at +-1 frame.
   Data: `~/parol6/data/bringup/sync_test.csv` on the Jetson.

## Capturing a good calibration (Step 3)

25–40 pairs; board 0.3–1.2 m away; tilt up to ~45° about both axes; cover the corners and edges of
both images (coverage ≥ 70 %); hold still for each save; matte board, even light, no glare. Recalibrate
after any knock to the head or lens refocus.
