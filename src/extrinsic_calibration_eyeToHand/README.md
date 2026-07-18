# extrinsic_calibration

Eye-to-hand (eye-on-base) extrinsic calibration between the robot base
frame (B) and the Intel RealSense D455 color optical frame (C), built
around `easy_handeye`. Implements the procedure in `extrinsic_val.txt`:
a robot pose-to-TF adapter, checkerboard detection/pose-estimation with
reprojection-error gating, stationary-sample acquisition with duplicate
rejection, an `easy_handeye` eye-on-base backend (Tsai-Lenz via
`visp_hand2eye_calibration`), independent holdout validation, and
repeatability / end-effector-vs-tooltip comparison tools.

Targets **Ubuntu 16.04 / ROS Kinetic / Python 2.7 / OpenCV 3.x**, matching
the `realsense-ros` (ROS1) package already vendored in this workspace.

Throughout, `A_T_B` means "pose of frame B expressed in frame A" (sectiond
4): `P_A = A_T_B * P_B`. The final result is `B_T_C`.

## One-time system setup

`easy_handeye` (v0.3.1), `easy_handeye_msgs` and `rqt_easy_handeye` are
vendored under `src/easy_handeye/`. Its Tsai-Lenz solver runs as a ViSP
service that is **not** vendored (it is a system package):

```bash
sudo apt-get update
sudo apt-get install ros-kinetic-visp-hand2eye-calibration
```

Then build the workspace:

```bash
cd /home/wu/Documents/project/ROS/initial_location_ws
catkin_make --pkg easy_handeye_msgs easy_handeye rqt_easy_handeye extrinsic_calibration
```

The robot pose topics (`/cartesian_position/pose/end_effector`,
`/cartesian_position/pose/tooltip`) are published as `lwr_controllers/
PoseRPY`, whose package is built in the separate `kuka_ws` workspace, not
here. `kuka_ws` and `initial_location_ws` are independent catkin
workspaces (neither `--extend`s the other), so sourcing both
`devel/setup.bash` files in the same shell does **not** work -- each one
recomputes `ROS_PACKAGE_PATH`/`PYTHONPATH` from its own build-time chain
and overwrites whatever the previous source put there. Use `env.sh`
instead of `source devel/setup.bash` in every new shell you use for this
package:

```bash
source /home/wu/Documents/project/ROS/initial_location_ws/src/extrinsic_calibration/env.sh
```

## Before writing/running any calibration logic (sections 5-6)

1. Inspect both robot pose topics interactively:

   ```bash
   rosrun extrinsic_calibration inspect_pose_topic.py /cartesian_position/pose/end_effector
   rosrun extrinsic_calibration inspect_pose_topic.py /cartesian_position/pose/tooltip
   ```

   Confirms message type, units, quaternion order/normalization, and lets
   you perform the controlled-movement checks from section 6 (move in a
   known direction, rotate, return to start).

2. Verify the end-effector-to-tooltip transform is constant while the
   robot moves (section 5):

   ```bash
   rosrun extrinsic_calibration check_ee_tooltip_consistency.py
   ```

3. Edit `config/default.yaml` (or a copy) to match what you found: units
   (`pose_adapter.position_unit`), which frame you'll calibrate against
   (`robot_moving_frame: end_effector` or `tooltip`), the robot base TF
   frame name, and the checkerboard geometry (measure the pitch with
   calipers; confirm 12x9 means inner corners, not squares -- section 8).

## Running the calibration (sections 3, 20, 35)

1. Start the D455 color stream (or reuse an already-running one):

   ```bash
   roslaunch fast_launch realsense.launch
   ```

   Note the color optical frame name it publishes (printed at startup by
   `checkerboard_detector_node`, or `rostopic echo -n1
   /camera/color/camera_info | grep frame_id`) -- you'll pass it as
   `tracking_base_frame` below; this project never hard-codes it
   internally (section 10), but `easy_handeye` needs a fixed string.

2. Mount the checkerboard rigidly per section 9, then launch the
   calibration pipeline:

   ```bash
   roslaunch extrinsic_calibration calibrate_eye_on_base.launch \
       robot_moving_frame:=end_effector \
       robot_base_frame:=base_link \
       tracking_base_frame:=camera_color_optical_frame
   ```

   This brings up: the pose-to-TF adapter for the selected frame only, the
   checkerboard detector (live OpenCV window with corner overlay,
   reprojection error, distance/tilt), the sample recorder, and
   `easy_handeye`'s eye-on-base backend + RViz.

3. Move the robot through 25-35 geometrically diverse poses (section 17:
   front-facing, horizontal/vertical tilts, in-plane rotation, combined
   rotations, distance variation -- start with 15-30 deg per axis, section
   18). **Stop the robot completely at each pose.** The sample recorder
   auto-captures once the robot pose AND the checkerboard pose have both
   been stable for `stability.settle_time_s`, rejecting near-duplicate
   poses (section 19) and enforcing the sample cap. Watch its log line for
   the running accepted-sample count and session directory.

   Manual controls (useful if auto-capture is too conservative/lenient):

   ```bash
   rosservice call /sample_recorder_node/capture_sample
   rosservice call /sample_recorder_node/remove_sample "sample_index: 0"
   rosservice call /sample_recorder_node/clear_samples
   rosservice call /sample_recorder_node/save_session
   ```

4. Once you have 25-35 accepted samples, compute and save `B_T_C`:

   ```bash
   rosrun extrinsic_calibration finalize_calibration.py \
       _session_dir:=$(rosparam get /sample_recorder_node/... )   # printed in the node's log
   ```

   (The session directory is also printed at sample_recorder_node
   startup, e.g. `~/extrinsic_calibration_sessions/session_<timestamp>/`.)
   This writes `extrinsic_calibration_result.yaml` and
   `extrinsic_calibration_report.txt` into that directory, with `B_T_C`
   **and** its inverse `C_T_B` both explicitly labeled (section 30).

5. Inspect the result physically in RViz (section 22): camera near its
   real location, optical axis toward the workspace, no mirrored axes.

## Holdout validation (sections 23-26, 32)

With the camera/board/robot unchanged, collect 8-12 **new** poses that
were not used for calibration:

```bash
roslaunch extrinsic_calibration validate_holdout.launch \
    calibration_file:=/path/to/extrinsic_calibration_result.yaml \
    robot_moving_frame:=end_effector
# in a separate terminal:
rosrun extrinsic_calibration holdout_validation_node.py \
    _calibration_file:=/path/to/extrinsic_calibration_result.yaml
```

Prints and saves the checkerboard-mounting consistency (translation/
rotation RMSE via the coordinate-independent relative-rotation-angle
error, never Euler subtraction -- section 24) and the robot-vision loop
consistency (section 25), then classifies Pass/Warning/Fail against the
section 26 thresholds in `config/default.yaml`'s `acceptance_criteria`.
The verdict is merged back into the calibration YAML's `validation` key.

## Repeatability and end-effector-vs-tooltip comparison (sections 28-29)

```bash
rosrun extrinsic_calibration compare_calibrations.py \
    calibration_run_A/extrinsic_calibration_result.yaml \
    calibration_run_B/extrinsic_calibration_result.yaml
```

Exits `0` when both `B_T_C` estimates and their validation verdicts agree
within tolerance, `2` otherwise. Use this both for two independent runs
with the SAME moving frame (repeatability, section 28) and for one run per
moving frame (end-effector vs tooltip diagnostic, section 29) -- a large
disagreement in the latter case points at a pose-topic interpretation
problem, not at which frame to "trust".

## Publishing the calibration in normal operation (section 31)

```bash
roslaunch extrinsic_calibration publish_calibration.launch \
    calibration_file:=/path/to/extrinsic_calibration_result.yaml
```

Publishes exactly one static TF edge, `robot_base_frame -> D455 color
optical frame`. Do not run this together with `calibrate_eye_on_base.launch`
(which publishes a dummy placeholder edge on the same pair for
visualization while calibrating) or with `easy_handeye`'s own
`publish.launch` -- only one node may own that TF edge at a time.

## Recalibration triggers (section 33)

Repeat the whole procedure if the D455, its mount, the robot base, or the
checkerboard mount move or are impacted; not required for a plain ROS/robot
restart if nothing physically moved.

## Configuration

Every topic name, frame name, checkerboard geometry value, and every
stability/duplicate/reprojection/acceptance threshold is configurable in
`config/default.yaml` (loaded via each launch file's `config_file` arg) --
nothing is hard-coded in the Python modules. See
`src/extrinsic_calibration/config.py` for the full default set and
validation rules.

## What this package does NOT do

- It never assumes the D455 color optical frame name; it is always read
  from the live `CameraInfo` header (section 10). `easy_handeye` itself
  still needs that name as a launch argument -- confirm it matches what
  `checkerboard_detector_node` logs at startup.
- It never implements a new hand-eye solver (section 21); Tsai-Lenz runs
  through the vendored `easy_handeye` + `visp_hand2eye_calibration`.
- It never mixes end-effector and tooltip poses within one calibration
  dataset (section 5).
