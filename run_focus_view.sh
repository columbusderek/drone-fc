#!/bin/sh
# Live view of both stereo eyes with a focus score, on the Jetson's own monitor (for setting the M12 lenses).
# Run from a terminal on the Jetson desktop:   ~/parol6/drone-fc/run_focus_view.sh
# Keys in the window: r reset peaks, [ ] exposure down/up, 1 2 3 ROI size, q or Esc quit.
# Extra arguments go to vision/tools/focus_view.py, e.g.  --exposure 300   or   --swap
# The page is also served on port 8080 while it runs (http://<jetson>:8080 from the PC).
cd "$(dirname "$0")" || exit 1
git pull -q --ff-only || echo "(git pull failed, running the copy here)"
cd vision && exec python3 tools/focus_view.py --window "$@"
