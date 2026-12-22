#!/bin/sh
# Stereo calibration capture on the Jetson's own monitor (Step 3).  Run from a terminal on the Jetson desktop:
#   ~/parol6/drone-fc/run_calib_capture.sh
# Auto-capture is on: hold the board still in a new pose and it saves the pair (space saves by hand,
# a toggles auto, q finishes early).  After 30 pairs it calibrates and prints the REQ-A4 report.
# Data goes to ~/parol6/data/calib_<date>_<time>.  Extra arguments go to calib_capture.py (e.g. --target 40).
cd "$(dirname "$0")" || exit 1
git pull -q --ff-only || echo "(git pull failed, running the copy here)"
cd vision && exec python3 tools/calib_capture.py --camera /dev/video0 --auto \
    --out "$HOME/parol6/data/calib_$(date +%Y-%m-%d_%H%M)" "$@"
