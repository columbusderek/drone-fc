#!/bin/sh
# Visual odometry recorder (plan Step 8), on the Jetson, stereo head on the wrist.
# It owns the camera while it runs: close the depth viewer / focus viewer first.  Ctrl+C stops it.
# Marks the route's still stops and records frame pairs only while a route runs (the PC's arm session sends
# record on/off with `register`), into ~/parol6/data/vo_<date>_<time>/<run>/.  --always records from the start.
# TCP port 50660.  Extra arguments go to vision/tools/vo_record.py.
cd "$(dirname "$0")" || exit 1
git pull -q --ff-only || echo "(git pull failed, running the copy here)"
cd vision || exit 1
exec python3 tools/vo_record.py "$@"
