# Jetson handoff (Claude Code on the Jetson)

Read first: `AGENTS.md` (incl. the Jetson section), `docs/PROJECT_CONTEXT.md`, `vision/README.md`, `vision/docs/CONVENTIONS.md`.

## The machine (2026-12-04)
- Jetson Orin Nano **Super** Developer Kit, 8 GB. Hostname `derek-jetson`, user `derek`, Ethernet 192.168.1.98.
- JetPack **6.2.1**, L4T **R36.4.4**, kernel 5.15.148-tegra (OOT). UEFI/QSPI firmware 36.4.7.
- Runs from the **NVMe** (`/dev/nvme0n1p1`, Bestoss 256 GB). The microSD card holds an untouched copy of the same
  system as a fallback (pick it in UEFI Boot Manager, Esc at the NVIDIA logo).
- Power mode MAXN SUPER (`sudo nvpmodel -q`). Ubuntu 22.04, Python 3.10, CUDA 12.6, VPI 3.2, system OpenCV from JetPack.

## Hard rules
- **Kernel is held** (`apt-mark showhold`: nvidia-l4t-kernel, -dtbs, -headers). Never unhold or upgrade it; never
  point apt at r36.5 (it would deliver 36.5.2, which Arducam does not list); never install JetPack 7. Ordinary
  `apt upgrade` is fine. Ask the user before any apt-mark, bootloader, extlinux, device-tree or nvpmodel change.
- The arm stays on the PC. Nothing here opens a serial port to the Teensy or commands motion.
- Data (recordings, calibration image sets) goes in `~/parol6/data/`, not git. Code and configs go in git.
- Vision code lives in this repo since 2026-12-22 (clone at `~/parol6/drone-fc`), before that in `parol6-generic`.
- Pull before starting; commit and push only as AGENTS.md says.

## Tasks now (before the cameras arrive) — done 2026-12-04, results in PROJECT_CONTEXT Status
1. `sudo apt install -y python3-pip git chrony v4l-utils` and `sudo pip3 install jetson-stats` (jtop); confirm chrony
   is syncing (`chronyc tracking`).
2. Check the system OpenCV: `python3 -c "import cv2; print(cv2.__version__); print([l.strip() for l in cv2.getBuildInformation().splitlines() if 'GStreamer' in l])"`
   (the build info pads with spaces, so a plain `'GStreamer: YES' in ...` test gives a false negative).
   Needs >= 4.7 (for `cv2.aruco.CharucoDetector`) and GStreamer. Do **not** pip-install opencv-python (it hides the
   system build and has no GStreamer). If the system build is older than 4.7, stop and report.
3. Install the rest of `vision/requirements.txt` with pip `--user`, skipping opencv. Then run the vision self-test:
   `cd vision && python3 tools/synth_dataset.py ~/parol6/data/synth_selftest --views 30 --seed 1 &&
   python3 tools/stereo_calibrate.py ~/parol6/data/synth_selftest && python3 -m unittest discover -s tests -t .`
   All four REQ-A4 checks must PASS and the tests must be OK, as on the PC.
4. Record the results (versions, test output summary) in `docs/PROJECT_CONTEXT.md` Status, commit and push.

## When the B0266 stereo kit arrives (do with the user) — steps 1-3 done 2026-12-05, step 4 partly (see vision/README.md)
1. User connects the CamArray HAT to **CAM1** (the CSI connector nearest the DC barrel jack), power off.
2. Driver: `cd ~ && wget https://github.com/ArduCAM/MIPI_Camera/releases/download/v0.0.3/install_full.sh &&
   chmod +x install_full.sh && ./install_full.sh -m arducam`, reboot. Confirm the kernel hold is still in place after.
3. `v4l2-ctl --list-devices`, `v4l2-ctl -d /dev/video0 --list-formats-ext`: record formats, sizes, rates
   (expect side-by-side 2560x800 GRAY8/Y10; confirm). This answers the open question in PROJECT_CONTEXT.
4. Grab a frame with GStreamer or `v4l2-ctl --stream-mmap --stream-count=1 --stream-to=frame.raw`, split left/right,
   check both eyes, sync (same exposure timing) and orientation. Write the working source string into vision/README.md.
5. Then Step 3 calibration with `vision/tools/calib_capture.py` (`--headless` over ssh) and `stereo_calibrate.py`.
