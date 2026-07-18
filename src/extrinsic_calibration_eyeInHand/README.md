# extrinsic_calibration_eyeInHand

Eye-in-hand (eye-on-hand) extrinsic calibration between the robot's
selected hand frame (end-effector or tooltip) and the Intel RealSense D455
color optical frame, built around `easy_handeye`. This is the sibling of
the `extrinsic_calibration` package in this workspace, which performs the
eye-to-hand (eye-on-base) case; see that package's README/`extrinsic_val.txt`
for the mirror-image procedure. Implements the procedure in
`extrinsic_val_eyeInHand.txt`: a robot pose-to-TF adapter, checkerboard
detection/pose-estimation with reprojection-error gating, stationary-sample
acquisition with duplicate rejection, an `easy_handeye` eye-on-hand backend
(Tsai-Lenz via `visp_hand2eye_calibration`), independent holdout validation
against a world-fixed checkerboard, and repeatability / end-effector-vs-
tooltip comparison tools.

**Physical setup, opposite of the eye-to-hand package:** the D455 is
rigidly mounted ON the robot (it moves with the end-effector/tooltip); the
checkerboard is rigidly mounted on a FIXED external stand, tripod, wall or
table and never moves. The robot moves the camera through diverse
viewpoints of the stationary board.

Targets **Ubuntu 16.04 / ROS Kinetic / Python 2.7 / OpenCV 3.x**, matching
the `realsense-ros` (ROS1) package already vendored in this workspace.

Throughout, `A_T_B` means "pose of frame B expressed in frame A" (section
4): `P_A = A_T_B * P_B`. The final result is `H_T_C`, where `H` is
whichever of the end-effector/tooltip frames the camera is mounted to --
**not** `B_T_C`; unlike the eye-to-hand package, `B_T_C` is not a static
transform here because the camera moves with the robot.

## One-time system setup

`easy_handeye` (v0.3.1), `easy_handeye_msgs` and `rqt_easy_handeye` are
vendored under `src/easy_handeye/` (shared with the eye-to-hand package).
Its Tsai-Lenz solver runs as a ViSP service that is **not** vendored (it is
a system package):

```bash
sudo apt-get update
sudo apt-get install ros-kinetic-visp-hand2eye-calibration
```

Then build the workspace:

```bash
cd /home/wu/Documents/project/ROS/initial_location_ws
catkin_make --pkg easy_handeye_msgs easy_handeye rqt_easy_handeye extrinsic_calibration_eyeInHand
```

The robot pose topics (`/cartesian_position/pose/end_effector`,
`/cartesian_position/pose/tooltip`) are published as `lwr_controllers/
PoseRPY`, whose package is built in the separate `kuka_ws` workspace, not
here. Use `env.sh` instead of `source devel/setup.bash` in every new shell
you use for this package (see that package's comments for why):

```bash
source /home/wu/Documents/project/ROS/initial_location_ws/src/extrinsic_calibration_eyeInHand/env.sh
```

## Before writing/running any calibration logic (sections 5-6)

1. Inspect both robot pose topics interactively:

   ```bash
   rosrun extrinsic_calibration_eyeInHand inspect_pose_topic.py /cartesian_position/pose/end_effector
   rosrun extrinsic_calibration_eyeInHand inspect_pose_topic.py /cartesian_position/pose/tooltip
   ```

2. Verify the end-effector-to-tooltip transform is constant while the
   robot moves (section 5) -- this determines which frame it is safe to
   say the D455 is "rigidly mounted to":

   ```bash
   rosrun extrinsic_calibration_eyeInHand check_ee_tooltip_consistency.py
   ```

3. Edit `config/default.yaml` (or a copy) to match what you found: units
   (`pose_adapter.position_unit`), which frame the D455 is mounted to
   (`robot_moving_frame: end_effector` or `tooltip`), the robot base TF
   frame name, and the checkerboard geometry (measure the pitch with
   calipers; confirm 12x9 means inner corners, not squares -- section 8).

## Physical mounting (section 9)

* Mount the D455 rigidly on the robot (flange, end-effector housing, or a
  tool bracket) -- no flex, cabling that does not stress the mount as the
  robot moves.
* Mount the checkerboard rigidly on a **fixed, external, non-moving**
  stand -- tripod, wall bracket, or heavy table clamp. It must stay
  visible to the D455 through the intended range of robot motion without
  collision.
* Mark both mounts so accidental movement of either can be detected. Do
  not touch either after sample acquisition begins.

## Running the calibration (sections 3, 20, 35)

1. Start the D455 color stream (or reuse an already-running one):

   ```bash
   roslaunch fast_launch realsense.launch
   ```

   Note the color optical frame name it publishes -- pass it as
   `tracking_base_frame` below.

2. Launch the calibration pipeline:

   ```bash
   roslaunch extrinsic_calibration_eyeInHand calibrate_eye_in_hand.launch \
       robot_moving_frame:=end_effector \
       robot_base_frame:=base_link \
       tracking_base_frame:=camera_color_optical_frame
   ```

   This brings up: the pose-to-TF adapter for the selected hand frame only,
   the checkerboard detector (watching the fixed board; live OpenCV window
   with corner overlay, reprojection error, distance/tilt), the sample
   recorder, and `easy_handeye`'s eye-on-hand backend (`eye_on_hand:=true`)
   + RViz.

3. Move the robot (carrying the camera) through 25-35 geometrically
   diverse viewpoints of the stationary board (section 17). **Stop the
   robot completely at each pose.** The sample recorder auto-captures once
   the robot pose AND the checkerboard pose have both been stable for
   `stability.settle_time_s`, rejecting near-duplicate poses (section 19)
   and enforcing the sample cap. Watch its log line for the running
   accepted-sample count and session directory.

   Manual controls (useful if auto-capture is too conservative/lenient):

   ```bash
   rosservice call /sample_recorder_node/capture_sample
   rosservice call /sample_recorder_node/remove_sample "sample_index: 0"
   rosservice call /sample_recorder_node/clear_samples
   rosservice call /sample_recorder_node/save_session
   ```

4. Once you have 25-35 accepted samples, compute and save `H_T_C`:

   ```bash
   rosrun extrinsic_calibration_eyeInHand finalize_calibration.py \
       _session_dir:=<session directory printed by sample_recorder_node at startup>
   ```

   This writes `extrinsic_calibration_eye_in_hand_result.yaml` and
   `extrinsic_calibration_eye_in_hand_report.txt` into that directory, with
   `H_T_C` **and** its inverse `C_T_H` both explicitly labeled (section 30).
   `H_T_C` is the pose of the D455 relative to whichever hand frame was
   selected -- it is small (a few cm), not the robot-to-camera distance.

5. Inspect the result physically in RViz (section 22): move the robot and
   confirm the camera frame visibly tracks the moving hand frame (not the
   base), and that the reconstructed, stationary checkerboard stays near
   its real physical location as the robot moves.

## Holdout validation (sections 23-26, 32)

With the camera mount and checkerboard stand unchanged, collect 8-12
**new** poses that were not used for calibration:

```bash
roslaunch extrinsic_calibration_eyeInHand validate_holdout.launch \
    calibration_file:=/path/to/extrinsic_calibration_eye_in_hand_result.yaml \
    robot_moving_frame:=end_effector
# in a separate terminal:
rosrun extrinsic_calibration_eyeInHand holdout_validation_node.py \
    _calibration_file:=/path/to/extrinsic_calibration_eye_in_hand_result.yaml
```

Because the checkerboard is fixed in the world, a correct calibration makes
the checkerboard's pose in the robot **base** frame (`B_T_G = B_T_H . H_T_C
. C_T_G`) nearly constant across all holdout poses -- this is the mirror
image of the eye-to-hand package's check, where the constant quantity was
the checkerboard's pose in the moving hand frame. Prints and saves this
world-consistency RMSE (translation/rotation, via the coordinate-
independent relative-rotation-angle error, never Euler subtraction --
section 24), plus a camera-frame robot-vision loop consistency check
(section 25: predicts the checkerboard's appearance in the camera from
robot kinematics + calibration + the known world-fixed board location, and
compares it against what the camera actually observes), then classifies
Pass/Warning/Fail against the section 26 thresholds in
`config/default.yaml`'s `acceptance_criteria`. The verdict is merged back
into the calibration YAML's `validation` key.

## Repeatability and end-effector-vs-tooltip comparison (sections 28-29)

```bash
rosrun extrinsic_calibration_eyeInHand compare_calibrations.py \
    calibration_run_A/extrinsic_calibration_eye_in_hand_result.yaml \
    calibration_run_B/extrinsic_calibration_eye_in_hand_result.yaml
```

Exits `0` when both `H_T_C` estimates and their validation verdicts agree
within tolerance, `2` otherwise. Use this for two independent runs with the
SAME hand frame (repeatability, section 28). For the end-effector-vs-
tooltip diagnostic (section 29), remember the two `H_T_C` results are
relative to **different** parent frames (E vs T) -- the script prints a
reminder to compose each with the verified `E_T_T` (from
`check_ee_tooltip_consistency.py`) before drawing conclusions from a large
raw difference.

## Publishing the calibration in normal operation (section 31)

```bash
roslaunch extrinsic_calibration_eyeInHand publish_calibration.launch \
    calibration_file:=/path/to/extrinsic_calibration_eye_in_hand_result.yaml
```

Publishes exactly one static TF edge, `<hand frame> -> D455 color optical
frame` (`H -> C`). **This is not `B -> C`** -- the camera moves with the
robot, so that edge cannot be static. The (dynamic) `B -> H` edge must
already be published elsewhere during normal operation (the robot driver /
`robot_state_publisher`, not this package); TF then composes `B -> H -> C`
into a live `B -> C` automatically. Do not run this together with
`calibrate_eye_in_hand.launch` (which publishes a dummy placeholder edge on
the same pair for visualization while calibrating) or with `easy_handeye`'s
own `publish.launch` -- only one node may own the `H -> C` edge at a time.

## Recalibration triggers (section 33)

Repeat the whole procedure if the D455's mount on the robot, the
checkerboard, its stand, or the robot base move or are impacted; not
required for a plain ROS/robot restart if nothing physically moved.

## Configuration

Every topic name, frame name, checkerboard geometry value, and every
stability/duplicate/reprojection/acceptance threshold is configurable in
`config/default.yaml` (loaded via each launch file's `config_file` arg) --
nothing is hard-coded in the Python modules. See
`src/extrinsic_calibration_eyeInHand/config.py` for the full default set
and validation rules.

## What this package does NOT do

- It never assumes the D455 color optical frame name; it is always read
  from the live `CameraInfo` header (section 10). `easy_handeye` itself
  still needs that name as a launch argument -- confirm it matches what
  `checkerboard_detector_node` logs at startup.
- It never implements a new hand-eye solver (section 21); Tsai-Lenz runs
  through the vendored `easy_handeye` + `visp_hand2eye_calibration`, with
  `eye_on_hand: true`.
- It never mixes end-effector and tooltip poses within one calibration
  dataset (section 5).
- It never publishes a static `B -> C` edge (section 31) -- only the truly
  fixed `H -> C` edge; publishing a fake-static `B -> C` would freeze the
  camera in place in the TF tree even though it physically moves with the
  robot.
