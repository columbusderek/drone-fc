# Plan Step 8: visual odometry with the stereo head on the wrist (plan, 2026-12-15)

> FOLLOW_UP, `host/`, `model/` and `run_arm_session.bat` here mean the arm repo, `parol6-generic`.

Status (2026-12-16): recorder, hand-eye and first vo_route recording done; VO prototype with bundle adjustment passes the loop-closure exit (0.31 %) on that one recording. Fast route planned (`model/vo_route_fast.json`, firmware fast_joints_v1 uploaded; bring-up routes per joint first). Each powered run needs the user's OK.

Plan exit (plan.txt): drift under 1 % of path length on repeatable arm trajectories, ground truth from the
arm's forward kinematics (FK). The plan's Step 8 is visual-*inertial*; the head has **no IMU**, so it splits:

- **8a, stereo visual odometry (VO)**, cameras only, against FK. This document.
- **8b, add an IMU** (later, user's choice): the drone-fc sensor board on the head (its IMU is already
  logged on the arm, `host/rig_capture.py`), or a separate IMU on the frame clock. Then the FC filter's
  vision fusion against the same ground truth.

## How a run works

1. Usual session with the head: `run_arm_session.bat --allow-normal-moves --tool stereo_head --j5-rms-ma 800
   --j3-rms-ma 1500 --j4-gap-deg 1.13`, homing, `ready`.
2. The Jetson records the cameras the whole run (both eyes, timestamps on the Jetson clock) into
   `~/parol6/data/vo_<date>/`.
3. `register vo_route`: the arm stops at each route stop; at each stop the session asks the Jetson to
   **mark** it (frame number at the still moment, plus a full-size still pair). The mark is made on the
   Jetson's own clock, so the PC and Jetson clocks need no syncing. The arm's pose at the stop (FK) is the
   ground truth there; between stops there is none.
4. `homepose`, `off`.
5. Offline: VO over the recording; at each stop compare VO's camera pose with FK's, after the hand-eye
   transform (below). Drift at stop k = position error / camera path length up to k. The first stop is
   repeated at the end (loop closure: same arm pose, so any difference is VO drift).

## Ground truth: camera to holder (hand-eye)

FK gives the holder; the camera sits ~0.1 m from it. The transform holder -> left camera (X) is solved once
per mounting from a ChArUco board laid flat on the bench: ~15 stops looking at it from different angles,
board pose per stop from the stereo pair, then a solve of A X B = Y (board fixed on the bench) with the FK
poses: closed form (Park & Martin), then Gauss-Newton on the board corners' world positions (mm).
Route: `host/plan_handeye_route.py` -> `model/handeye_route.json`. Board poses: `vision/tools/handeye_boards.py`
on the Jetson (marks' full-size pairs). Solve: `host/hand_eye.py --jetson vo_<...>` ->
`model/hand_eye_stereo_head.json`.
Residuals per stop are reported (they also show how good FK is with this payload). Re-done whenever the head
is remounted.

Limits of the truth: the wrist model is good to about 1-1.5 deg with a payload (drone rig, 2026-12-15) and
the arm flexes (`flex_model.py`). At 0.1-0.3 m lever that is a few mm, against 20 mm allowed (1 % of 2 m).

## Route (planned, `model/vo_route.json`, `host/plan_vo_route.py`)

- 10 stops near standby, cameras **looking down at the bench** from 0.17-0.45 m (inside the depth check's
  good range, Step 7), J1 120-200, J2 35-65, J3 65-95, J4 standby +-20, J5 100-140.
- Stops spread out in camera position, ordered nearest-neighbour, first stop repeated at the end.
  Camera path between stops **1.96 m** (1 % = 20 mm). Steps 150-280 mm, turns 7-50 deg per leg.
- J3 gravity load at most 66 % of its 1500 mA hold at any stop (standby itself is 65 %).
- Every leg planned with the arm.py Planner (STEREO_HEAD boxes, backlash approach); arm.py re-checks each leg
  before sending it. The loop can be run several times in a session for repeatability.

## Scene

- The room must be **lit** (the 2026-12-15 night frame was almost all noise at exposure 681).
- The bench under the route needs **texture**: clutter, or printed random-texture sheets laid flat. A bare
  bench gives VO nothing to track.
- Nothing may move in view during a run (no hands in the scene).

## Work, in order

1. **Recorder + mark on the Jetson** -- done 2026-12-16: `run_vo_record.sh` (`vision/tools/vo_record.py`,
   `vision/p6v/vo_record.py`), capture-station protocol on port 50660; `register` / `capture` accept
   `stereo_head`. Head routes keep the arm and head above the bench floor (controller box top + 25 mm), in the
   planner and in the session's re-check (route setting `bench_floor_m`).
2. **Hand-eye route + solve** -- planned and built 2026-12-16 (`plan_handeye_route.py`, `handeye_boards.py`,
   `hand_eye.py`; synthetic tests). Run: board flat on the bench under the standby camera, `run_vo_record.sh`
   on the Jetson, `ready`, `register handeye_route`, `homepose`; then `hand_eye.py --jetson <folder>`.
3. **First recording** of `vo_route` (lit room, textured bench), the loop run 2-3 times.
4. **VO prototype offline** (Python on the Jetson, recorded logs): FAST/ORB features + KLT tracking on the
   rectified left image, stereo triangulation, frame-to-frame PnP with RANSAC, keyframes; evaluate drift.
   **Built 2026-12-16** (`vision/p6v/vo.py`, `tools/vo_run.py`, `host/vo_eval.py`; Shi-Tomasi + KLT, row NCC
   stereo, keyframe PnP): on the first vo_route recording loop closure 11.8 mm / 2168 mm = **0.55 %** (board
   truth), mid-route up to 3.3 % at single stops; 63 frames/s in Python on the Jetson.
   **Windowed bundle adjustment added** (`p6v/ba.py`, landmarks across keyframes): loop closure **0.31 %**
   (7.3 mm / 2309 mm), single stops 1-2.4 % (heading drift in fast turns); 55 frames/s. Next: a second
   recording. **Faster motion** (`--step 2/3`, up to ~90 deg/s): 0.27-0.41 %, 0 lost; velocity prediction on;
   holding keyframes back in fast turns did not help (off). Details in FOLLOW_UP.
5. **Port to C++/CUDA** in `vision/core` (as Steps 6-7), real time on the Jetson; same numbers on the logs. (2026-12-20: cuVSLAM tried instead, 128 mm against our 15 mm on the slow room run, and on EuRoC flights it equals ours and beats it with an IMU; FOLLOW_UP.)
   **Decided 2026-12-20 (Derek): we go on with our own VO and add the IMU ourselves**, for the freedom to improve it
   ("our home built VO + IMU is as good as other options and provides flexibility for improvement"). cuVSLAM stays
   installed on the Jetson (`~/parol6/cuvslam`) as a yardstick on the same data, not as the drone's estimator.
   Work before the port, in order:
   a. **Brightness leveling into `vo.py`** for pictures without an exposure log (now only in `tools/euroc_score.py`),
      checked on EuRoC flights not used to make it, and unchanged numbers on our room recordings. **Done 2026-12-20** (-25 / -31 % on two unseen flights).
   b. **Gyro-aided tracking** on EuRoC (it has the IMU): the gyro predicts the turn between frames for KLT and PnP. **Built 2026-12-20**: little gain alone (0.140 -> 0.130 m, six flights).
   c. **Visual-inertial estimate**: IMU preintegration in the windowed bundle adjustment (gravity, velocity, biases);
      the yardstick is cuVSLAM + IMU on the same flights (0.056 m mean on four). **Built 2026-12-20** (`vision/p6v/vio.py`):
      0.059 m mean on six flights against cuVSLAM's 0.074; not real time in Python (mean 152 ms per picture).
   d. **Trust signal**: VO says when its estimate cannot be trusted (too little view left, IMU and vision disagree).
      **Built 2026-12-20** (`vision/p6v/trust.py`): 3 of 1336 wrong pictures missed on unseen flights, no false alarm in 6 min.
      **Movers left out, 2026-12-21** (`vio.py` `gate_*`): points the IMU contradicts do not count; a sheet passing or sliding over 55 % of the view
      costs 3-4 cm (median, unseen flights) instead of 0.7-4.9 m.
      **IMU not fixed to the cameras, 2026-12-21** (FOLLOW_UP): works if, all at once, tilt angle within 1 deg, time within
      3 ms, dampers swing at most 0.1 deg and 0.2 mm, extra vibration 0.3 m/s^2. Beyond that a mover can pull it off unnoticed.
      **Landmark memory, trial 2026-12-21** (`memory.py`, off by default): takes out drift when a known place is seen again;
      unseen flights clean 5.6 -> 4.3 cm. Confidence reworked the same day: on three fresh flights the error is beyond
      3 x the claim 1-3 % of the time (was 3-14 %), but 8 % with a loose IMU. That is open before it is adopted.
      Layers if adopted: motion and memory on the Jetson, GPS fused only in the flight controller.
   e. **Beam IMU on the head** (hardware, FC review V2/V3 in drone-fc), then the same tests on the arm.
6. Repeat on a second route looking out into the room (1-3 m depth), once the bench route passes.

Open: motion speed during legs (VO needs overlap between frames: at 50 frames/s the current leg speeds are
expected to be fine; checked on the first recording), and the IMU choice for 8b.
