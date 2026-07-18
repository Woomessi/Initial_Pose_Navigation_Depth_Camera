# Ultrasound Probe Placement Pipeline — Summary

End-to-end pipeline that turns a RealSense point cloud of the neck into a
robot end-effector motion to a clinician-selected ultrasound probe pose.
Three nodes, three workspaces:

```
neck_point_cloud_acquisition        neck_target_pose_computation         ultrasound_traj_cartesian_node
(initial_location_ws)         -->    (initial_location_ws)         -->    (kuka_ws)
"freeze a point cloud"               "pick 3 points, compute pose"        "move the arm there smoothly"
```

## Flowchart

```mermaid
flowchart LR
    A(["Freeze point cloud\nneck_point_cloud_acquisition"]) -->|"/neck_point_cloud_frozen\n/realsense_pose_in_base"| B(["Click target/head/foot\ncompute + confirm pose\nneck_target_pose_computation"])
    B -->|"/ee_cartesian_target"| C(["Smooth move to pose\nultrasound_traj_cartesian_node"])
    C --> D(["Robot end effector\nat probe pose"])
```

<details>
<summary>Detailed flowchart (internal state machines)</summary>

```mermaid
flowchart TD
    subgraph M1["Module 1 — neck_point_cloud_acquisition (initial_location_ws)"]
        A0["Load E_T_C calibration YAML\nWait for fresh /cartesian_position/pose/end_effector"] --> A1["READY_TO_CAPTURE"]
        A1 -->|"rostopic pub /neck_point_cloud/capture"| A2["CAPTURING\n10-30 RealSense depth+color frames\nmedian-fused"]
        A2 --> A3["PROCESSING\nDeproject to 3D, B_T_C = B_T_E * E_T_C\ncrop / voxel downsample / remove outliers"]
        A3 -->|checks pass| A4(["FROZEN"])
        A3 -->|checks fail| A1
        A4 -->|"rostopic pub /neck_point_cloud/reset"| A1
    end

    A4 --> P1["/neck_point_cloud_frozen (cloud)\n/realsense_pose_in_base (B_T_C)"]

    subgraph M2["Module 2 — neck_target_pose_computation (initial_location_ws)"]
        P1 --> B0["WAITING_FOR_FROZEN_DATA\nassociate cloud + camera pose, build Kd-tree"]
        B0 --> B1["WAIT_TARGET"]
        B1 -->|"RViz Publish Point #1"| B2["WAIT_HEAD"]
        B2 -->|"RViz Publish Point #2"| B3["WAIT_FOOT"]
        B3 -->|"RViz Publish Point #3"| B4["COMPUTING\nPCA local plane fit -> normal\nhead-foot dir -> tangent-plane probe frame\napply safe_offset, convert to flange pose (E_T_P)"]
        B4 -->|valid| B5(["POSE_READY\ncommand held, not sent"])
        B4 -->|invalid| B1
        B5 -->|"rostopic pub /neck_target_pose/confirm"| B6(["TARGET_SENT"])
    end

    B6 -->|"/ee_cartesian_target (PoseRPY, base frame)"| C0

    subgraph M3["Module 3 — ultrasound_traj_cartesian_node (kuka_ws)"]
        C0["Reject if beyond max_total_linear/angular_dist\nelse split into legs if beyond max_linear/angular_dist"] --> C1["Quintic (5th-order) interpolation:\nposition SmoothTraj + orientation slerp\n@ SubSteps Hz control_timer_"]
        C1 -->|"more legs queued"| C1
        C1 -->|"legs done"| C2(["Hold final pose\nwait for next target"])
    end

    C1 --> C3["/lwr/one_task_inverse_kinematics/command"]
    C3 --> R["KUKA LWR robot moves\nend effector to selected probe pose"]
```

</details>

## 1. Acquire and freeze the neck point cloud (`neck_point_cloud_acquisition`)

- Loads eye-in-hand calibration `E_T_C`, waits for a fresh EE pose (`B_T_E`), grabs
  10–30 RealSense depth+color frames, median-fuses them, deprojects to 3-D,
  transforms into the base frame (`B_T_C = B_T_E · E_T_C`), crops/voxel-downsamples/
  removes outliers, and **latches** the result on `/neck_point_cloud_frozen`.
- State machine: `INITIALIZING → WAITING_FOR_ROBOT_POSE → READY_TO_CAPTURE →
  CAPTURING → PROCESSING → FROZEN`.

**Commands:**
```bash
source /home/wu/Documents/project/ROS/initial_location_ws/devel/setup.bash
roslaunch neck_point_cloud_acquisition neck_point_cloud_acquisition.launch

# wait for state == READY_TO_CAPTURE, then:
rostopic pub -1 /neck_point_cloud/capture std_msgs/Empty "{}"
rostopic echo /neck_point_cloud/state            # -> FROZEN
rostopic echo /neck_point_cloud/capture_result

# to discard and reacquire:
rostopic pub -1 /neck_point_cloud/reset std_msgs/Empty "{}"
rostopic pub -1 /neck_point_cloud/capture std_msgs/Empty "{}"
```
Output consumed downstream: `/neck_point_cloud_frozen` (cloud) +
`/realsense_pose_in_base` (frozen camera pose `B_T_C`).

## 2. Select target + compute candidate pose (`neck_target_pose_computation`)

- Subscribes to the frozen cloud/pose, builds a Kd-tree, waits for **three ordered
  RViz clicks**: target → head-side → foot-side (each snapped to the nearest cloud
  point).
- Fits a local plane by PCA around the target, orients the normal toward the
  camera, builds a probe frame from the head→foot direction projected onto the
  tangent plane, applies a `safe_offset` (default 0.30 m) standoff, then converts
  probe TCP pose → flange pose (`E_T_P`, pure `+Z` translation of
  `probe_tool_length_m`) → `lwr_controllers/PoseRPY` (ZYX).
- The converted robot command is **held**, not sent, until an explicit confirm.
- State machine: `WAITING_FOR_FROZEN_DATA → WAIT_TARGET → WAIT_HEAD → WAIT_FOOT →
  COMPUTING → POSE_READY → (confirm) → TARGET_SENT`.

**Commands:**
```bash
source /home/wu/Documents/project/ROS/initial_location_ws/devel/setup.bash
roslaunch neck_target_pose_computation neck_target_pose_computation.launch
# (starts the node, the live probe_tip TF broadcaster, and RViz)

# In RViz: set Fixed Frame = lwr_base_link, then "Publish Point" 3x in order:
#   1) target point   2) head-side point   3) foot-side point

rostopic echo /neck_target_pose/state             # -> POSE_READY
rostopic echo /neck_target_pose/result

# Confirm to actually send the command to the robot trajectory node:
rostopic pub -1 /neck_target_pose/confirm std_msgs/Empty "{}"
# -> publishes once, unlatched, to /ee_cartesian_target ; state -> TARGET_SENT

# To discard current selection (frozen cloud kept) and start over:
rostopic pub -1 /neck_target_selection/reset std_msgs/Empty "{}"
```
Output consumed downstream: `/ee_cartesian_target` (`lwr_controllers/PoseRPY`,
absolute target pose in base frame, sent exactly once per confirmed candidate).

## 3. Move the end effector to the target (`ultrasound_traj_cartesian_node`, in `kuka_ws`)

- Subscribes to `/ee_cartesian_target` (absolute base-frame target) and
  `/cartesian_position/pose/end_effector` (current pose).
- On a new target: rejects it outright if it exceeds the absolute safety
  ceiling (`max_total_linear_dist`/`max_total_angular_dist`); otherwise, if it
  exceeds the per-leg chunk size (`max_linear_dist`/`max_angular_dist`), splits
  it into N equal-fraction waypoints (legs).
- Each leg is executed as a smooth 5th-order-polynomial (quintic) motion:
  position via `SmoothTraj`, orientation via quaternion slerp with the same
  quintic time-scaling (no gimbal lock). Leg duration is stretched (never
  shortened) so linear/angular speed stays under `max_linear_vel`/
  `max_angular_vel`.
- Publishes the interpolated pose at a fixed `SubSteps` Hz (default 100 Hz) to
  `/lwr/one_task_inverse_kinematics/command`, which the KUKA LWR IK controller
  tracks (no Cartesian velocity limiting happens downstream of this node).
- After the last leg, holds the final pose and waits for the next target.

**This node has no manual "commands" to trigger a move** — it is a background
executor; it starts moving automatically the instant Module 2's confirm step
publishes to `/ee_cartesian_target`.

**Commands (launch only):**
```bash
source /home/wu/Documents/project/ROS/kuka_ws/devel/setup.bash
rosrun ultrasound_trajectory ultrasound_traj_cartesian_node
# (or via whatever launch file brings up the KUKA LWR stack + this node)

# Optional: watch it execute
rostopic echo /lwr/one_task_inverse_kinematics/command
```

## Full run order

```bash
# Terminal A — bring up the robot/IK stack + trajectory executor (kuka_ws)
roslaunch <kuka bringup launch>            # includes ultrasound_traj_cartesian_node

# Terminal B — Module 1
roslaunch neck_point_cloud_acquisition neck_point_cloud_acquisition.launch
rostopic pub -1 /neck_point_cloud/capture std_msgs/Empty "{}"

# Terminal C — Module 2
roslaunch neck_target_pose_computation neck_target_pose_computation.launch
# click target, head, foot in RViz
rostopic pub -1 /neck_target_pose/confirm std_msgs/Empty "{}"
# -> robot smoothly moves the end effector to the selected probe pose
```

## Eye-in-hand calibration file (`E_T_C`)

```
/home/wu/extrinsic_calibration_eye_in_hand_sessions/session_20260713_161415/extrinsic_calibration_eye_in_hand_result.yaml
```

- Set via the `hand_eye_calibration_file` param of `neck_point_cloud_acquisition`
  (`config/params.yaml`); confirmed present on disk.
- Direction is auto-detected from each entry's own `parent_frame`/`child_frame`
  metadata (matched against top-level `hand_frame`/`color_optical_frame`), never
  from the entry key name — the file stores `H_T_C`/`C_T_H`, not
  `end_effector_T_camera` as the original spec assumed.
- Its camera child frame is `camera_color_optical_frame` (color, not depth) —
  must equal `camera_frame_id`, or the node refuses to start.
- Its `robot_base_frame: base_link` field is a synthetic calibration-time label;
  the real base frame on this machine is `lwr_base_link` (`base_frame_id`
  param) — the two names refer to the same physical frame numerically.

## Key configuration parameters to check before running

**`neck_point_cloud_acquisition/config/params.yaml`**
| Param | Default | Why it matters |
|---|---|---|
| `hand_eye_calibration_file` | path above | wrong/stale file → wrong `B_T_C`, cloud lands in the wrong place |
| `base_frame_id` | `lwr_base_link` | must match the live TF root, not a guess |
| `camera_frame_id` | `camera_color_optical_frame` | must match the calibration file's camera child frame |
| `workspace_min/max_x/y/z` | placeholder box (±1 m / -0.2–1.5 m) | **must be tuned** to the real observation pose/phantom location via `/neck_point_cloud_debug` in RViz, or the crop discards the neck (or keeps background) |
| `voxel_leaf_size` | 0.003 m | downsampling resolution vs. point count |
| `outlier_filter_type` (+ `outlier_mean_k`/`outlier_stddev_mul` or `outlier_radius`/`outlier_min_neighbors`) | `statistical` | controls how aggressively noise is removed |
| `maximum_translation_change` / `maximum_rotation_change` | 1.5 mm / ~0.75° | robot-stationarity gate during the multi-frame capture |
| `minimum_depth`/`maximum_depth` | 0.1 / 1.0 m | RealSense valid-range clipping |

**`neck_target_pose_computation/config/params.yaml`**
| Param | Default | Why it matters |
|---|---|---|
| `probe_tool_length_m` | 0.075 m | **not independently validated** — must equal the actual mounted probe+connector length; directly shifts the flange target along the probe's beam axis |
| `probe_long_axis` / `probe_beam_axis` | `+Y` / `+Z` | node refuses to start on any other value — must match the physical probe's real axis convention |
| `safe_offset` | 0.075 m | standoff distance from the skin surface along the outward normal before final approach |
| `maximum_snap_distance` | 0.015 m | rejects RViz clicks too far from any cloud point |
| `local_surface_radius` / `minimum_local_point_count` | 0.03 m / 50 | neighbourhood used for the PCA plane fit — too small/sparse destabilizes the normal estimate |
| `maximum_plane_rms_error` / `maximum_target_projection_distance` | 0.01 m / 0.01 m | reject a bad local-plane fit (e.g. clicked on an edge/discontinuity) |
| `minimum_head_foot_distance` / `maximum_head_foot_distance` | 0.01 m / 0.5 m | sanity range for the head/foot click separation |
| `block_publication_near_gimbal_lock` / `gimbal_lock_epsilon` | true / 0.001 | blocks sending a command through a ZYX Euler singularity |

**`ultrasound_traj_cartesian_node` (rosparams in `kuka_ws`, no yaml file — set via launch/CLI)**
| Param | Default | Why it matters |
|---|---|---|
| `T_nom` | 5.0 s | minimum/nominal motion duration per leg |
| `max_linear_vel` / `max_angular_vel` | 0.05 m/s / 0.3 rad/s | speed ceiling; stretches leg duration, never exceeded |
| `max_linear_dist` / `max_angular_dist` | 0.5 m / 1.57 rad | per-leg chunk size — bigger moves auto-split into waypoints |
| `max_total_linear_dist` / `max_total_angular_dist` | 2.0 m / 3.0 rad | absolute reject ceiling — catches gross typo/unit errors in `/ee_cartesian_target` |

## Key frames

| Symbol | Meaning |
|---|---|
| `B` | Robot base frame (`lwr_base_link`) |
| `E` | Robot flange/end-effector frame |
| `C` | RealSense color-optical camera frame |
| `P` | Ultrasound probe TCP frame (`E` offset by `probe_tool_length_m` along local `+Z`) |

`B_T_C = B_T_E · E_T_C` (Module 1) → click-derived `B_T_P,target` (Module 2) →
`B_T_E,target = B_T_P,target · (E_T_P)^-1` (Module 2) → `/ee_cartesian_target`
→ quintic Cartesian motion to `/lwr/one_task_inverse_kinematics/command`
(Module 3, `ultrasound_traj_cartesian_node`).
