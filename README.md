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
| `tools/make_cube_markers.py cube_markers.png` | Print sheet of the five marker-cube labels (design: `../docs/MARKER_CUBE.md`, CAD: `cad/marker_cube_mount.scad`). |

Library `p6v/`: `geom` (poses, projection, triangulation), `board` (ChArUco spec, detection, rendering),
`synth` (ray-cast stereo renderer with lens distortion), `calib` (calibration + metrics), `capture` (sources, guidance).

## Status (2026-11-27)

- 14 tests pass (`python -m unittest discover -s tests -t .`), including an end-to-end synthetic run:
  reprojection 0.08 px, epipolar p95 0.12 px, known distance 0.03 % median; truth: focal within 0.03 %,
  baseline within 0.01 %, rotation within 0.004°.
- `configs/board.json` is a **placeholder** until the AndyMark board is identified and its square size entered (`verified: true`).
- Not yet run on real cameras. Camera access on the Jetson must be confirmed when the kit arrives (below).

## Setup

PC (Windows): `setup_vision_env.bat` (repo root) makes the conda env `C:\Users\colum\miniforge3\envs\parol6-vision` (Miniforge, conda-forge: python 3.11, numpy, opencv, pyserial), like the sim env; `fetch_wheels.ps1` is an offline fallback;
`run_vision_selftest.bat` renders a synthetic set, calibrates it and runs the tests.

Jetson (JetPack): use the system OpenCV, which has GStreamer (pip wheels do not):
`python3 -c "import cv2; print(cv2.__version__); print('GStreamer' in cv2.getBuildInformation())"` → needs ≥ 4.7 for `cv2.aruco.CharucoDetector`.
JetPack 6.2.1 ships OpenCV 4.8.0 with GStreamer 1.20.3; do not pip-install opencv. Its numpy (1.21) is too old: `pip3 install --user "numpy>=1.24,<2"` (stay below 2, the system cv2 is built against numpy 1.x). Self-test verified there 2026-12-04.

B0266 on the Jetson — confirm on arrival, then record the working source string here:
1. Install Arducam's driver for the Camarray HAT / OV9281; `v4l2-ctl --list-devices` and `v4l2-ctl -d /dev/video0 --list-formats-ext`.
2. The HAT presents both eyes as one side-by-side frame (default `--layout side_by_side`; `--swap` if left/right are reversed). If it shows two devices, use `--layout two --camera-right ...`.
3. Prefer an 8-bit mono format (GRAY8); if only 10-bit (Y10) is offered, use a GStreamer pipeline that converts to GRAY8, e.g. `--camera "v4l2src device=/dev/video0 ! video/x-raw,format=GRAY8,width=2560,height=800 ! appsink"` (adjust to what step 1 lists).
4. Fix exposure and gain manually for calibration (no auto exposure), and lock the M12 lens focus before calibrating.

## Capturing a good calibration (Step 3)

25–40 pairs; board 0.3–1.2 m away; tilt up to ~45° about both axes; cover the corners and edges of
both images (coverage ≥ 70 %); hold still for each save; matte board, even light, no glare. Recalibrate
after any knock to the head or lens refocus.
