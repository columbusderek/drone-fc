#!/bin/sh
# Live stereo depth and its check against a flat board (plan Step 7).  Runs on the Jetson, page on port 8080.
# From the PC use run_depth_view.bat.  Extra arguments go to vision/tools/depth_view.py.
cd "$(dirname "$0")" || exit 1
git pull -q --ff-only || echo "(git pull failed, running the copy here)"
cd vision || exit 1
(cmake -S core -B core/build && cmake --build core/build -j4) > /tmp/p6v_core_build.log 2>&1 ||
    { echo "The C++ core did not build, see /tmp/p6v_core_build.log"; exit 1; }
exec python3 tools/depth_view.py "$@"
