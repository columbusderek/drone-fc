#!/bin/sh
# Live marker-cube pose from the stereo head (plan Step 4), on the Jetson's own monitor.
# Run from a terminal on the Jetson desktop:   ~/parol6/drone-fc/run_track_cube.sh
# Keys: s start/stop a static repeatability run, c clear it, q or Esc quit.  Extra arguments go to
# vision/tools/track_cube.py (e.g. --static 300 to collect 300 poses and stop).
cd "$(dirname "$0")" || exit 1
git pull -q --ff-only || echo "(git pull failed, running the copy here)"
cd vision || exit 1
# The C++ core (vision/core); without it the tools fall back to the slower Python version.
(cmake -S core -B core/build && cmake --build core/build -j4) > /tmp/p6v_core_build.log 2>&1 ||
    echo "(C++ core did not build, see /tmp/p6v_core_build.log)"
exec python3 tools/track_cube.py "$@"
