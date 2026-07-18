# eye_in_hand_target_acquisition

Open-loop **"capture - calculate - move"** target acquisition for an
eye-in-hand Intel RealSense camera mounted on the KUKA LWR 4+ end-effector.

Source: [`src/eye_in_hand_target_node.cpp`](src/eye_in_hand_target_node.cpp)

## What it does

1. Loads a stored eye-in-hand hand-eye calibration (`T_E_C`) from a YAML file.
2. Streams color + depth from the RealSense via `librealsense2`, aligns depth
   to color, and detects a chessboard in the color image with OpenCV.
3. Deprojects the chessboard-centre pixel into the camera frame
   (`p_C_target`) using the RealSense SDK (`rs2_deproject_pixel_to_point`).
4. Transforms the point into the robot base frame using the current
   end-effector pose (`T_B_E`) and the hand-eye calibration (`T_E_C`):

   ```
   p_B_target = T_B_E * T_E_C * p_C_target
   ```
5. Applies a fixed offset along **positive robot base-frame Z** (default
   `0.3 m`) and copies the current end-effector orientation unchanged to form
   the desired absolute end-effector pose.
6. Latches this pose on a single successful acquisition (triggered by a ROS
   service) and publishes it **once**, latched, on `/ee_cartesian_target` for
   the existing `ultrasound_traj_cartesian_node` to execute.

This node performs **no trajectory generation** and **never** publishes
directly to `/lwr/one_task_inverse_kinematics/command`. Its only
robot-motion output is the single absolute target pose on
`/ee_cartesian_target`.

## Coordinate frames

| Symbol | Frame |
|---|---|
| `{B}` | Robot base frame |
| `{E}` | Robot end-effector frame (`/cartesian_position/pose/end_effector`) |
| `{C}` | RealSense color-optical camera frame |
| `{T}` | Target point at the chessboard centre |

`T_E_C` is read from the calibration YAML with its direction inferred from
the transform's own `parent_frame` / `child_frame` metadata against the
file's top-level `hand_frame` / `color_optical_frame` fields — **never**
from the file name or from a hardcoded key name (`H_T_C` vs `C_T_H`). If the
file stores `T_C_E` instead, it is inverted automatically
(`T_E_C = inverse(T_C_E)`).

## ROS interface

| | Topic / Service | Type | Notes |
|---|---|---|---|
| Subscribes | `/cartesian_position/pose/end_effector` | `lwr_controllers/PoseRPY` | Current EE pose, base frame |
| Publishes | `/ee_cartesian_target` | `lwr_controllers/PoseRPY` (latched) | Desired absolute EE pose, base frame |
| Service | `~acquire` | `std_srvs/Trigger` | Attempt one acquisition and latch the target |
| Service | `~reset` | `std_srvs/Trigger` | Clear a latched target (no robot motion) |

## State machine

```
WAITING_FOR_INPUTS  --(calibration loaded + camera ready + pose received)-->  IDLE
IDLE  --(~acquire, succeeds)-->  ACQUIRING  --(success)-->  LATCHED  --(publish)-->  published on /ee_cartesian_target
IDLE  --(~acquire, fails)-->  ACQUIRING  --(failure)-->  IDLE   (target unchanged, failure reason returned)
LATCHED  --(~acquire)-->  rejected ("already latched, call ~reset first")
LATCHED  --(~reset)-->  IDLE   (stored target cleared, no motion triggered)
```

The latched target is never recalculated or overwritten once published.

## Parameters

All parameters are private (`~param`); defaults live in
[`config/params.yaml`](config/params.yaml).

| Parameter | Default | Meaning |
|---|---|---|
| `calibration_yaml_path` | *(session path)* | Hand-eye calibration YAML file |
| `chessboard_cols` / `chessboard_rows` | 12 / 9 | Inner-corner grid size |
| `chessboard_pitch_m` | 0.013 | Corner pitch [m] |
| `color_width` / `color_height` / `color_fps` | 640 / 480 / 30 | Color stream mode (must be supported by the connected camera) |
| `depth_width` / `depth_height` / `depth_fps` | 640 / 480 / 30 | Depth stream mode |
| `warmup_frames` | 30 | Frames discarded after pipeline start |
| `depth_window_size` | 7 | Odd-sized neighbourhood for median depth |
| `min_valid_depth_samples` | 5 | Minimum valid samples in the window |
| `min_valid_depth_m` / `max_valid_depth_m` | 0.1 / 2.0 | Accepted depth range |
| `camera_color_frame_name` / `camera_depth_frame_name` | `camera_color_optical_frame` / `camera_depth_optical_frame` | Expected optical-frame identities, cross-checked against the calibration file |
| `ee_pose_topic` | `/cartesian_position/pose/end_effector` | Current EE pose input |
| `target_topic` | `/ee_cartesian_target` | Target pose output |
| `ee_pose_timeout_sec` | 0.5 | Max age of the current EE pose to be considered valid |
| `base_z_offset_m` | 0.3 | Safety offset along **positive base-frame Z** |
| `num_observations_avg` | 1 | Consecutive observations averaged before latching |
| `publish_mode` | `once` | `once` (single latched publish) or `repeat` (also re-publish at `publish_rate_hz`) |
| `visualize` | false | Show a live OpenCV debug window (detected corners, centre pixel, current state) |
| `visualize_rate_hz` | 15.0 | Refresh rate of the debug window while idle |
| `record_output_dir` | `$HOME/eye_in_hand_target_records` | Where timestamped acquisition records are saved |

## Building

The node depends on `lwr_controllers/PoseRPY`, which is built in `kuka_ws`,
not in this workspace. Source `kuka_ws` first so the build extends it:

```bash
source /opt/ros/kinetic/setup.bash
source /home/wu/Documents/project/ROS/kuka_ws/devel/setup.bash
cd /home/wu/Documents/project/ROS/initial_location_ws
catkin_make --pkg eye_in_hand_target_acquisition
```

System dependencies used: `librealsense2` (2.50, `/usr/local`), OpenCV 3.3.1
(ROS-bundled), `yaml-cpp`, `Eigen3`, `Boost` (filesystem/system).

## Running

```bash
source /home/wu/Documents/project/ROS/initial_location_ws/devel/setup.bash
roslaunch eye_in_hand_target_acquisition eye_in_hand_target.launch
```

Once the log shows `State: IDLE (waiting for acquisition trigger)`, place
the chessboard fully within the camera's field of view, keep the robot and
camera stationary, and trigger acquisition:

```bash
rosservice call /eye_in_hand_target_node/acquire
```

On success, the desired pose is published once (latched) on
`/ee_cartesian_target`, and `ultrasound_traj_cartesian_node` (started
separately) executes the motion. To re-acquire, clear the latch first:

```bash
rosservice call /eye_in_hand_target_node/reset
rosservice call /eye_in_hand_target_node/acquire
```

## Diagnostics and records

Every acquisition attempt logs the detected centre pixel, median depth,
`p_C_target`, the current EE pose, `T_E_C`, `p_B_target` before the offset,
and the final desired pose. On success, a timestamped record is written to
`record_output_dir`, e.g.:

```yaml
acquisition_timestamp: 20260714_165648
calibration_file_path: /home/wu/extrinsic_calibration_eye_in_hand_sessions/session_20260713_161415/extrinsic_calibration_eye_in_hand_result.yaml
current_end_effector_pose: {x: ..., y: ..., z: ..., roll: ..., pitch: ..., yaw: ...}
camera_frame_target_point: [x, y, z]
base_frame_chessboard_centre: [x, y, z]
applied_offset_vector: [0, 0, 0.3]
final_desired_end_effector_pose:
  position: [x, y, z]
  orientation_rpy: [roll, pitch, yaw]
```

## Failure handling

The node never publishes a partial or invalid target and never modifies an
already-latched one. `~acquire` returns `success: false` with a specific
reason (and the node stays running) when, among other conditions:

- The calibration file is missing, unparsable, or its direction can't be
  determined — this is a **fatal, startup-time** error instead (the node
  refuses to start).
- No RealSense device is detected, or a requested stream mode isn't
  supported by the connected camera.
- The complete chessboard isn't detected.
- Too few valid depth samples exist near the centre pixel, or the median
  depth falls outside the configured valid range.
- Deprojection or the base-frame transform produces non-finite values.
- No valid (received + finite + recent) current end-effector pose exists.
- The calibration's camera frame matches neither the configured color nor
  depth optical-frame name (camera-frame identity is never assumed).

## Tested

Verified end-to-end against a real Intel RealSense D435 and the running
KUKA LWR simulation: calibration direction inference, RealSense pipeline
startup/alignment, chessboard detection, median-depth deprojection, the
full `T_B_E * T_E_C * p_C_target` transform chain, offset application,
latching/publish, `~reset` → re-`~acquire` cycling, record-file output, and
the `visualize` debug window (confirmed to stay live/responsive rather than
freezing between acquisitions).

Not exercised on hardware: `num_observations_avg > 1` (multi-observation
averaging) and the depth-optical-frame calibration branch (this session's
calibration is expressed directly in the color optical frame).
