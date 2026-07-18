# neck_point_cloud_acquisition

Module 1 of the ultrasound-probe-placement pipeline: **RealSense neck-surface
point-cloud acquisition and freezing**. See the original specification for
the full system context; this package implements only Module 1.

Source: [`src/neck_point_cloud_acquisition_node.cpp`](src/neck_point_cloud_acquisition_node.cpp)

## What it does

1. Loads a stored eye-in-hand hand-eye calibration (`E_T_C`) from a YAML
   file, determining the transform's direction from the file's own recorded
   `parent_frame`/`child_frame` metadata (never from the file name or a
   hardcoded key name).
2. Subscribes to the current end-effector pose (`B_T_E`) and requires at
   least one valid, fresh sample before any capture is permitted.
3. On an explicit capture command, acquires ~10-30 depth+color frames from a
   RealSense camera via `librealsense2`, aligning depth to color and fusing
   the sequence with a per-pixel median filter (robust to isolated noise
   without needing to reimplement the camera projection model).
4. Deprojects the fused depth image to 3-D with the RealSense SDK, then
   transforms into the robot base frame:
   `B_T_C = B_T_E * E_T_C`, `p_B = B_T_C * p_C`.
5. Crops to a configurable workspace box, voxel-downsamples, and removes
   outliers (all via PCL), then publishes a single **latched**
   `sensor_msgs/PointCloud2` on `/neck_point_cloud_frozen`.
6. Holds that cloud unchanged until an explicit reset + recapture.

This node performs **no** RViz-click handling, **no** surface-normal
estimation, **no** head/foot direction or probe-pose computation, and
**never** publishes `/ee_cartesian_target` or any robot motion command.

## Important: environment discrepancies found and how they were resolved

The original Module 1 specification (`module1.txt`) made several
assumptions that do not match this machine. This implementation was adapted
to the real environment rather than the literal spec text; verify these
before trusting the defaults on a different machine.

* **Calibration file field names.** The spec assumed fields named
  `end_effector_T_camera` / `camera_T_end_effector`. The real file
  (`extrinsic_calibration_eye_in_hand_result.yaml`) instead stores `H_T_C`
  and `C_T_H` entries, each with `parent_frame`/`child_frame`/
  `translation_xyz_m`/`quaternion_xyzw`/`matrix_4x4`, plus top-level
  `hand_frame`/`color_optical_frame` fields. This node ignores the entry key
  names entirely and instead matches every entry's `parent_frame`/
  `child_frame` pair against `hand_frame`/`color_optical_frame`, inverting
  if necessary — the same approach already used by the sibling
  `eye_in_hand_target_acquisition` package in this workspace.
* **Calibration camera frame is the color optical frame, not depth.**
  `H_T_C`'s `child_frame` is `camera_color_optical_frame`. Because of this,
  the node **always** aligns depth to color internally and deprojects using
  color intrinsics, regardless of the `enable_color` parameter (which only
  controls whether RGB is attached to the *output* cloud). At startup the
  node verifies the calibration's camera frame equals the configured
  `camera_frame_id` and refuses to start otherwise — the depth-optical-frame
  calibration case is not implemented in this version.
* **`base_frame_id` defaults to `lwr_base_link`, not `base_link`/`base`.**
  Checked directly against the live TF tree (`rosrun tf tf_echo`) with the
  robot's `robot_state_publisher` running: the true root is
  `lwr_base_link` (parent `world`). The calibration YAML's own
  `robot_base_frame: base_link` field is a synthetic label that a
  calibration-time script (`extrinsic_calibration_eyeInHand/scripts/
  pose_to_tf_node.py`) assigned to the *same physical frame* by republishing
  `/cartesian_position/pose/end_effector` as a TF edge rooted at an
  arbitrary name — it is not the URDF's frame name. Numerically the two
  labels refer to the same frame; only the string differs. Re-verify if the
  robot description changes.
* **PoseRPY convention.** `lwr_controllers/PoseRPY` is `position{x,y,z}` +
  `orientation{roll,pitch,yaw}`, in **radians**, using the **ZYX** Euler
  order (`R = Rz(yaw)·Ry(pitch)·Rx(roll)`, i.e. `KDL::Rotation::RPY`/
  `GetRPY`), representing `B_T_E` directly (not its inverse). This was
  confirmed by reading the actual message definition and two independently
  existing consumer nodes (`ultrasound_traj_cartesian_node.cpp`,
  `eye_in_hand_target_node.cpp`), not assumed.
* **Camera model mismatch (flag for you to double-check).** The
  calibration file's description text mentions a D455, but the camera
  actually connected on this machine (verified via `rs-enumerate-devices`)
  is an **Intel RealSense D435**. The sibling package's README states it was
  tested against a D435 with this same calibration file, which suggests the
  D455 mention is likely just stale/generic comment text rather than
  evidence of an actual camera swap — but hand-eye calibration is specific
  to the physical camera unit's internal offset, so please confirm this
  wasn't calibrated on a different physical device before trusting results.
* **Workspace crop box, depth range, and outlier-filter parameters** are
  placeholder defaults (see `config/params.yaml`) since they depend on the
  observation pose and phantom placement, which weren't available to
  measure here. Use `/neck_point_cloud_debug` in RViz to tune them for your
  actual setup, per spec section 18/31.4.

## Coordinate frames

| Symbol | Frame | Name used here |
|---|---|---|
| `B` | Robot base frame | `lwr_base_link` (`base_frame_id` param) |
| `E` | Robot end-effector flange frame | implicit in `/cartesian_position/pose/end_effector` |
| `C` | RealSense depth camera frame | `camera_color_optical_frame` (`camera_frame_id` param) -- depth is always aligned to color |

## ROS interface

| | Topic | Type | Notes |
|---|---|---|---|
| Subscribes | `/cartesian_position/pose/end_effector` | `lwr_controllers/PoseRPY` | Current EE pose, base frame |
| Subscribes | `/neck_point_cloud/capture` | `std_msgs/Empty` | Trigger one capture (only honoured in `READY_TO_CAPTURE`) |
| Subscribes | `/neck_point_cloud/reset` | `std_msgs/Empty` | Discard the frozen cloud (only honoured in `FROZEN`); never auto-recaptures |
| Publishes | `/neck_point_cloud_frozen` | `sensor_msgs/PointCloud2` (latched) | The frozen output cloud, base frame |
| Publishes | `/neck_point_cloud/state` | `std_msgs/String` (latched) | `INITIALIZING`\|`WAITING_FOR_ROBOT_POSE`\|`READY_TO_CAPTURE`\|`CAPTURING`\|`PROCESSING`\|`FROZEN`\|`ERROR` |
| Publishes | `/neck_point_cloud/capture_result` | `std_msgs/String` (latched) | Human-readable result of the last capture attempt (success, reason, frame/point counts, timestamps) |
| Publishes | `/realsense_pose_in_base` | `geometry_msgs/PoseStamped` (latched) | `B_T_C` for the frozen acquisition, for RViz sanity-checking |
| Publishes (optional) | `/neck_point_cloud_debug` | `sensor_msgs/PointCloud2` | Uncropped, unfiltered base-frame cloud from the last attempt, for tuning the workspace box; never used by Module 2 |

Module 2/3 must only ever read `/neck_point_cloud_frozen`.

## State machine

```
INITIALIZING --(calib + camera OK)--> WAITING_FOR_ROBOT_POSE --(first valid pose)--> READY_TO_CAPTURE
READY_TO_CAPTURE --(/capture)--> CAPTURING --(N frames)--> PROCESSING --(checks pass)--> FROZEN
PROCESSING/CAPTURING --(any check fails)--> READY_TO_CAPTURE  (failure reason on capture_result)
FROZEN --(/reset)--> READY_TO_CAPTURE   (cloud discarded, no auto-recapture)
FROZEN --(/capture)--> rejected, logged, no state change
Calibration or RealSense init failure --> ERROR  (node stays alive but inert; restart required)
```

## Parameters

All parameters are private (`~param`); defaults live in
[`config/params.yaml`](config/params.yaml) (values and units documented
inline there).

Key groups: calibration/frame (`hand_eye_calibration_file`, `base_frame_id`,
`camera_frame_id`), RealSense stream config (`depth_*`, `color_*`,
`enable_color`, `minimum_depth`/`maximum_depth`), multi-frame acquisition
(`capture_frame_count`, `capture_timeout`, `minimum_valid_frame_count`),
robot stationarity (`maximum_translation_change`, `maximum_rotation_change`
[radians], `robot_pose_timeout`), point-cloud filtering
(`workspace_min/max_x/y/z`, `voxel_leaf_size`, `outlier_filter_type`
["statistical"|"radius"] + its parameters, `minimum_output_point_count`),
and publication/topic names.

## Building

```bash
source /opt/ros/kinetic/setup.bash
source /home/wu/Documents/project/ROS/sri_ws/devel/setup.bash   # provides lwr_controllers/PoseRPY (resolved via ROS_PACKAGE_PATH on this machine)
cd /home/wu/Documents/project/ROS/initial_location_ws
catkin_make --pkg neck_point_cloud_acquisition
```

Note: `rospack find lwr_controllers` resolves to `sri_ws/src/lwr_controllers`
on this machine (not `kuka_ws`, which also contains a byte-identical copy,
but the shell's `ROS_PACKAGE_PATH` only includes `sri_ws`). Source whichever
overlay is actually active in your shell.

System dependencies used: `librealsense2` (`/usr/local`), `yaml-cpp`,
`Eigen3`, `Boost` (filesystem/system), `PCL` 1.7 (`common`, `io`, `filters`).
All confirmed already installed on this machine.

## Running

```bash
source /home/wu/Documents/project/ROS/initial_location_ws/devel/setup.bash
roslaunch neck_point_cloud_acquisition neck_point_cloud_acquisition.launch
```

Once `/neck_point_cloud/state` reports `READY_TO_CAPTURE` (robot at the
observation pose and stationary), trigger a capture:

```bash
rostopic pub -1 /neck_point_cloud/capture std_msgs/Empty "{}"
rostopic echo /neck_point_cloud/state
rostopic echo /neck_point_cloud/capture_result
```

To discard and re-acquire:

```bash
rostopic pub -1 /neck_point_cloud/reset std_msgs/Empty "{}"
rostopic pub -1 /neck_point_cloud/capture std_msgs/Empty "{}"
```

## Independent validation procedure (module1.txt section 31)

Already exercised on this machine (real Gazebo-simulated KUKA LWR + a
physically connected RealSense D435, live `roscore`):

* **Calibration/base-frame validation**: node correctly identified the
  `H_T_C` entry as `E_T_C` directly (`parent_frame`/`child_frame` match) and
  logged its translation/quaternion.
* **Capture/freeze cycle**: `READY_TO_CAPTURE` → `/capture` → `CAPTURING`
  (20/20 valid frames) → `PROCESSING` → `FROZEN`, publishing a cloud with
  `header.frame_id = lwr_base_link` and ~8,800 points after cropping/
  downsampling/outlier removal.
* **Freeze stability**: repeated `/capture` requests while `FROZEN` are
  rejected (logged, no state change, cloud unchanged).
* **Reset/recapture cycle**: `/reset` → `READY_TO_CAPTURE` (cloud discarded,
  no automatic recapture) → `/capture` → new `FROZEN` cloud with a fresh
  timestamp and point count.

Not exercised here (needs a real/moving robot or a real neck phantom in
frame, neither available in this session):

* **Stationarity rejection** (section 31.5): intentionally moving the robot
  beyond `maximum_translation_change`/`maximum_rotation_change` during
  `CAPTURING` and confirming the capture is rejected with "Robot moved
  during acquisition". The Gazebo-simulated arm used for the above test was
  static throughout, so this path is implemented (geodesic rotation-angle
  comparison, immune to the roll≈±π wraparound observed in the live pose
  feed) but not exercised against real motion.
* **Physical/visual alignment** (section 31.1-31.2, 31.4): confirming in
  RViz that the cloud lands on the real neck phantom at the correct
  location, with continuous surface and removed background -- this needs
  the phantom in view and `workspace_min/max_*` tuned via
  `/neck_point_cloud_debug`, per the placeholder-parameters note above.
