#!/bin/sh
# Capture station for the registration route (plan Step 4), on the Jetson.
# It owns the camera while it runs: close the focus viewer and track_cube first.  Ctrl+C stops it.
# The PC asks it for static captures over TCP port 50660 (host/arm.py `register`).
# Extra arguments go to vision/tools/capture_station.py.
cd "$(dirname "$0")" || exit 1
git pull -q --ff-only || echo "(git pull failed, running the copy here)"
cd vision || exit 1
# The C++ core (vision/core); without it the tools fall back to the slower Python version.
(cmake -S core -B core/build && cmake --build core/build -j4) > /tmp/p6v_core_build.log 2>&1 ||
    echo "(C++ core did not build, see /tmp/p6v_core_build.log)"
exec python3 tools/capture_station.py "$@"
