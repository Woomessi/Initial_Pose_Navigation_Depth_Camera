# neck_target_pose_computation

Module 2 of the ultrasound-probe-placement pipeline: **three-point
interaction and target pose computation**. See `module2.txt` for the full
specification; this package implements only Module 2.

Source: [`src/neck_target_pose_computation_node.cpp`](src/neck_target_pose_computation_node.cpp)

## What it does

1. Subscribes to Module 1's frozen point cloud (`/neck_point_cloud_frozen`)
   and frozen camera pose (`/realsense_pose_in_base`), associates them by
   matching `header.frame_id` and `header.stamp`, and builds a PCL Kd-tree.
2. Accepts exactly three ordered `/clicked_point` selections: target,
   head-side, foot-side. Each click is snapped to the nearest frozen-cloud
   point via the Kd-tree and rejected if farther than `maximum_snap_distance`.
3. Fits a local plane around the target with PCA (Eigen
   `SelfAdjointEigenSolver` on the PCL-computed covariance matrix), projects
   the target onto it, and orients the normal toward the frozen camera
   origin.
4. Computes the head-to-foot direction, projects it onto the local tangent
   plane, and builds a right-handed probe coordinate system
   (`+Y` long axis toward the head, `+Z` beam into the tissue, `+X`
   completing the frame).
5. Applies a safe outward offset (`safe_offset`, default 0.30 m) to get the
   candidate probe TCP pose, then converts it to a candidate flange pose
   using the fixed tool transform `E_T_P`: identity rotation, pure
   translation of `probe_tool_length_m` along the flange's local +Z axis.
6. Publishes candidate geometry, and converts the candidate flange pose to
   `lwr_controllers/PoseRPY` (ZYX convention, matching
   `ultrasound_traj_cartesian_node.cpp`'s own `R_target` build). This
   converted command is held, **not** published yet, until an explicit
   confirm.
7. On `/neck_target_pose/confirm` (`std_msgs/Empty`), publishes the held
   command exactly once, unlatched, to `/ee_cartesian_target` for
   `ultrasound_traj_cartesian_node` (in `kuka_ws`) to execute. This is a
   lightweight, single-step confirmation gate built into this node -- there
   is no separate Module 3 / confirmation node anymore (it was removed as
   redundant with this gate; see "History" below). **Never** runs inverse
   kinematics and **never** publishes directly to
   `/lwr/one_task_inverse_kinematics/command`.

## Important: checked against the real environment, not just the spec text

* **`E_T_P` is not loaded from a calibration file.** There is no probe tool
  calibration file anywhere on this machine (checked with a filesystem
  search), and unlike Module 1's hand-eye calibration, the tool offset here
  isn't a fixed property of the robot -- it changes depending on whichever
  probe+connector is currently bolted to the flange. The user confirmed the
  transform's *form* directly: identity rotation, pure translation along
  the flange's local +Z axis. So instead of an invented YAML schema for a
  file that would need re-creating every time the connector changes, `E_T_P`
  is built directly in code from one scalar ROS parameter,
  `probe_tool_length_m` (default `0.0`, **not a validated value** -- measure
  the actual probe+connector length and set it before trusting
  `/target_end_effector_pose_candidate`). Because the transform's form is
  fixed and always valid by construction, there is no "diagnostic mode" or
  missing-calibration failure path any more: the flange pose is always
  computed and published whenever the probe pose is.
* **This design intentionally avoids touching `cartesian_position_node`**
  (in `kuka_ws`), which publishes `/cartesian_position/pose/tooltip` using
  its own hardcoded `tool_length = 0.275` (with a commented-out prior value
  of `0.22`, evidence that this number gets hand-edited whenever the
  mounted tool changes). That node's approach independently confirms the
  same transform *shape* (identity rotation, pure local-+Z offset) that the
  user confirmed here, which is reassuring, but that 0.275 m figure belongs
  to a different, general-purpose node and was never confirmed to be the
  actual ultrasound probe's length -- `probe_tool_length_m` is Module 2's
  own, independently-configurable parameter, not a mirror of that value.
* **Only the spec's default probe-axis convention is implemented.**
  `probe_long_axis`/`probe_beam_axis` exist as parameters, but the node
  refuses to start unless they equal the documented default (`"+Y"`/`"+Z"`)
  -- module2.txt section 21 explicitly warns "the software must not assume"
  any convention without confirming it against the physical probe, and
  there is no physical probe or documentation available in this session to
  validate an alternative axis mapping.
* **`base_frame_id` defaults to `lwr_base_link`**, matching what Module 1
  established by checking the live TF tree on this machine (not
  `base_link`/`base`). Module 2 requires the frozen cloud and the frozen
  camera pose to both carry this exact `frame_id`; a mismatch is treated as
  `ERROR` (see below), not silently tolerated.
* **Timestamp association is exact by construction.** Module 1 stamps
  `/neck_point_cloud_frozen` and `/realsense_pose_in_base` with the
  identical `ros::Time` for a given acquisition, so Module 2 checks
  `|Δstamp| < 1 ms` (an internal constant, not a parameter) rather than
  needing a loose tolerance. Because the two topics are independent latched
  publishers, they may arrive at a fresh subscriber in either order; a
  transient mismatch (one topic's old value paired with the other's new
  one) is treated as "not yet associated" and logged at WARN, not as a hard
  error -- only a persistent `frame_id` mismatch escalates to `ERROR`.

## History: Module 3 removed, confirmation folded in here

Earlier revisions of this pipeline had a separate `neck_target_confirmation`
package (Module 3) that re-validated Module 2's candidate, required a
two-step ARM+CONFIRM operator interaction, converted the flange pose to
`lwr_controllers/PoseRPY`, and published `/ee_cartesian_target`. That
package added a second re-validation pass over geometry this node had
already validated, plus a two-step interaction, for no independent safety
benefit -- it was removed. The `PoseStamped -> PoseRPY` conversion (ZYX
extraction, gimbal-lock guard, dual-branch disambiguation against the
current end-effector pose) and the final publish to `/ee_cartesian_target`
now live directly in `runComputing()`/`confirmCallback()` here, gated by a
single explicit confirm rather than a full second node.

## Coordinate frames

| Symbol | Frame | Name used here |
|---|---|---|
| `B` | Robot base frame | `lwr_base_link` (`base_frame_id` param) |
| `E` | Robot end-effector flange frame | matches Module 1's flange frame |
| `P` | Ultrasound probe TCP frame | offset from `E` by `probe_tool_length_m` along `E`'s local +Z axis |

All published points, directions and poses use `base_frame_id` as their
`frame_id`.

## Click order (fixed, never inferred from position)

```
1. Target point       -> /clicked_point (WAIT_TARGET)
2. Head-side point     -> /clicked_point (WAIT_HEAD)
3. Foot-side point     -> /clicked_point (WAIT_FOOT)
```

Head-to-foot direction is always `p_head - p_foot`. Set RViz's **Fixed
Frame** to `lwr_base_link` before using "Publish Point" -- clicks in any
other frame are rejected (not transformed), per the spec's own
recommendation for the simplest/safest implementation.

## ROS interface

| | Topic | Type | Notes |
|---|---|---|---|
| Subscribes | `/neck_point_cloud_frozen` | `sensor_msgs/PointCloud2` | Module 1's frozen cloud |
| Subscribes | `/realsense_pose_in_base` | `geometry_msgs/PoseStamped` | Module 1's frozen camera pose (`B_T_C`) |
| Subscribes | `/clicked_point` | `geometry_msgs/PointStamped` | RViz "Publish Point" |
| Subscribes | `/neck_target_selection/reset` | `std_msgs/Empty` | Clear selections/candidate, keep frozen cloud |
| Subscribes | `/neck_target_selection/undo` | `std_msgs/Empty` | Step back one selection (optional, implemented) |
| Subscribes | `/neck_target_pose/confirm` | `std_msgs/Empty` | Publish the held robot command for the current `POSE_READY` candidate (no-op if none pending) |
| Subscribes | `/cartesian_position/pose/end_effector` | `lwr_controllers/PoseRPY` | Current EE pose; used only to pick the closer ZYX branch when converting the candidate, never fed back into candidate geometry |
| Publishes (latched) | `/selected_target_point`, `/selected_head_point`, `/selected_foot_point` | `geometry_msgs/PointStamped` | Snapped (and, for head/foot, centroid-refined) click points |
| Publishes (latched) | `/corrected_target_surface_point` | `geometry_msgs/PointStamped` | `p_s`, the plane-projected target |
| Publishes (latched) | `/local_surface_normal` | `geometry_msgs/Vector3Stamped` | `n_out` |
| Publishes (latched) | `/head_foot_direction` | `geometry_msgs/Vector3Stamped` | `h_hat` (foot -> head, normalized) |
| Publishes (latched) | `/probe_long_axis_direction` | `geometry_msgs/Vector3Stamped` | `y_P` (tangent-plane projected) |
| Publishes (latched) | `/target_probe_pose_candidate` | `geometry_msgs/PoseStamped` | `B_T_P,target` |
| Publishes (latched) | `/target_end_effector_pose_candidate` | `geometry_msgs/PoseStamped` | `B_T_E,target`; always published alongside the probe pose (see `probe_tool_length_m` above) |
| Publishes (latched, optional) | `/target_local_surface_patch` | `sensor_msgs/PointCloud2` | Neighbourhood used for PCA |
| Publishes (latched) | `/neck_target_pose/state` | `std_msgs/String` | State machine value |
| Publishes (latched) | `/neck_target_pose/result` | `std_msgs/String` | Success/failure + metrics for the last click, computation, or confirmation |
| Publishes (**not** latched) | `/ee_cartesian_target` | `lwr_controllers/PoseRPY` | The confirmed robot command, for `ultrasound_traj_cartesian_node` (in `kuka_ws`) to execute; sent exactly once per confirmed candidate |

A downstream consumer of the candidate geometry topics should gate on
`/neck_target_pose/state == POSE_READY` -- a reset, new frozen cloud, or
invalid recomputation changes the state away from `POSE_READY` immediately
(latched geometry topics are not retracted; the state topic is the
authoritative freshness signal). `TARGET_SENT` means the held command for
that candidate has already been published to `/ee_cartesian_target`; it is
never re-sent, confirm or not.

## Visualization

Two distinct ways to see "the probe" in RViz, both included in the launch
file:

* **The candidate/target probe pose** -- appears once, after a completed
  three-click selection reaches `POSE_READY`. This is `/target_probe_pose_candidate`,
  shown as an axes marker via the `Pose` display already in
  `rviz/neck_target_pose_computation.rviz`.
* **A live probe-tip frame that tracks the robot continuously**, even
  before any clicks -- published by the small `probe_tip_tf_broadcaster`
  node (`src/probe_tip_tf_broadcaster.cpp`) as a static TF transform from
  the real flange link (`flange_link_id`, default `lwr_7_link` -- verified
  live to match `/lwr/tip` on this machine) to a new frame
  (`probe_tip_frame_id`, default `probe_tip`), offset by
  `(0, 0, probe_tool_length_m)` with identity rotation. Since it's attached
  to `lwr_7_link`, it moves live with the robot in RViz's `TF` display as
  the arm moves. Both this node and `neck_target_pose_computation_node`
  load the same `config/params.yaml`, so `probe_tip` always matches
  whatever `probe_tool_length_m` is currently set to -- there is no
  separate copy of the number to keep in sync.

  This is deliberately **not** the URDF's `tool`/`tool_ee`/`tcp` chain
  (see the "checked against the real environment" section above): that
  chain is a different, unrelated 0.1985 m offset with no functional
  consumers anywhere in this codebase, defined in a different workspace
  (`kuka_ws`). `probe_tip` is this package's own, self-contained
  visualization of its own parameter, independent of that chain.

## State machine

```
WAITING_FOR_FROZEN_DATA --(cloud+pose associated & valid)--> WAIT_TARGET
WAIT_TARGET --(click, snapped)--> WAIT_HEAD --(click, snapped)--> WAIT_FOOT --(click, snapped)--> COMPUTING
COMPUTING --(all checks pass, incl. PoseRPY conversion)--> POSE_READY   (robot command held, awaiting confirm)
COMPUTING --(any check fails, incl. Euler singularity)--> INVALID_SELECTION --(auto)--> WAIT_TARGET   (simplest recovery: clear all 3 points)
POSE_READY --(/neck_target_pose/confirm)--> TARGET_SENT   (held command published once to /ee_cartesian_target)
Any WAIT_*/POSE_READY/TARGET_SENT --(/reset)--> WAIT_TARGET   (frozen cloud retained; held command discarded)
New frozen cloud received --(any time)--> selections cleared, candidate invalidated, new Kd-tree --> WAIT_TARGET
Frozen data frame_id mismatch, or cloud too small/unconvertible --> ERROR
```

Clicks are only accepted in `WAIT_TARGET`/`WAIT_HEAD`/`WAIT_FOOT`; clicks in
any other state (including `POSE_READY`) are logged and ignored, matching
"a new click should not overwrite the result unless the operator explicitly
resets." `/neck_target_pose/confirm` is only honored in `POSE_READY` with a
held command pending; in any other state it is logged and ignored.
`TARGET_SENT` is terminal for that candidate -- `/undo` does not step back
out of it, matching the "published only once" behaviour Module 3 used to
enforce; use `/reset` (or a new three-click selection after it) to start a
new candidate.

## Parameters

All parameters are private (`~param`); defaults and units are documented
inline in [`config/params.yaml`](config/params.yaml). Groups: frame/input
topics (29.1), tool transform (29.2 -- simplified to a single
`probe_tool_length_m` scalar plus the axis-convention parameters, see
above), click association (29.3), local surface (29.4), direction/rotation
(29.5), safe offset (29.6), plus `minimum_cloud_point_count` (an addition
beyond the literal section 29 list, for the section 28.1 "point cloud
contains enough points" check), the reset/undo/status/debug topic names,
and the `PoseStamped -> PoseRPY` conversion/confirmation group
(`confirm_topic`, `robot_target_topic`, `current_end_effector_pose_topic`,
`block_publication_near_gimbal_lock`, `gimbal_lock_epsilon`,
`euler_roundtrip_tolerance` -- carried over from the removed Module 3, see
"History" above).

Several numeric thresholds (`maximum_head_foot_distance`,
`maximum_target_projection_distance`, `minimum_eigenvalue_separation`,
`minimum_tangent_projection_norm`) have no recommended range in the spec and
are placeholders tuned only against the Gazebo test scene described below —
re-tune against a real neck phantom before clinical use.

## Building

```bash
source /opt/ros/kinetic/setup.bash
source /home/wu/Documents/project/ROS/sri_ws/devel/setup.bash
cd /home/wu/Documents/project/ROS/initial_location_ws
catkin_make --pkg neck_target_pose_computation
```

Dependencies: `Eigen3`, `PCL` 1.7 (`common`, `kdtree`, `search`, `filters`),
`tf2_ros` (for `probe_tip_tf_broadcaster` only), and `lwr_controllers` (for
`PoseRPY`, used to build and publish `/ee_cartesian_target`; resolved via
the chained `kuka_ws`/`sri_ws` workspaces on this machine) -- all already
installed. No `yaml-cpp`/`Boost` dependency (no calibration file is loaded).

This builds two executables: `neck_target_pose_computation_node` (the
Module 2 logic) and `probe_tip_tf_broadcaster` (the live visualization
helper described above).

## Running

```bash
source /home/wu/Documents/project/ROS/initial_location_ws/devel/setup.bash
roslaunch neck_target_pose_computation neck_target_pose_computation.launch
```

This starts `neck_target_pose_computation_node`, `probe_tip_tf_broadcaster`,
and RViz together (pass `rviz:=false` to skip RViz).

Requires Module 1 already `FROZEN` (see
`neck_point_cloud_acquisition`'s README). Then, with RViz's Fixed Frame set
to `lwr_base_link`, use "Publish Point" three times in order (target, head,
foot):

```bash
rostopic echo /neck_target_pose/state
rostopic echo /neck_target_pose/result
```

Once `/neck_target_pose/state` reports `POSE_READY`, the converted robot
command is held but not yet sent. Confirm it to move the robot:

```bash
rostopic pub -1 /neck_target_pose/confirm std_msgs/Empty "{}"
```

This publishes exactly once to `/ee_cartesian_target`; state moves to
`TARGET_SENT`. Confirming again, or confirming with no candidate pending, is
a logged no-op.

To discard the current selection and start over (frozen cloud retained,
held command discarded if any):

```bash
rostopic pub -1 /neck_target_selection/reset std_msgs/Empty "{}"
```

## Independent validation procedure (module2.txt section 35)

Exercised live on this machine, in two passes: first against a real
RealSense D435 frozen cloud from Module 1 (Gazebo-simulated KUKA LWR), then
-- after a transient USB/camera hiccup on the shared RealSense connection
made re-capturing inconvenient -- against a synthetic frozen cloud (a known
flat 20x20 cm grid at z=0.15 m, camera at (0,0,0.5)) published directly to
`/neck_point_cloud_frozen`/`/realsense_pose_in_base`, which additionally
enables the spec's own synthetic-plane checks (section 35.1/35.2) with a
known ground-truth normal:

* **Frozen-data association**: correctly waited in
  `WAITING_FOR_FROZEN_DATA`, validated the associated cloud+pose pair
  (matching `frame_id="lwr_base_link"`, matching stamp), and moved to
  `WAIT_TARGET` -- reproduced against both the real D435 cloud and the
  synthetic cloud.
* **Full three-click sequence against real sensor data**: real coordinates
  sampled from the live D435 frozen cloud (target snap distance 1.3 mm,
  head/foot snap distances <10 μm, head-foot distance 20.9 cm) drove
  `WAIT_TARGET -> WAIT_HEAD -> WAIT_FOOT -> COMPUTING -> POSE_READY`. PCA
  found 221 neighbourhood points, eigenvalues
  `[4.68e-6, 6.72e-5, 1.13e-4]`, plane RMS residual 2.16 mm (< 3 mm limit),
  target projection distance 2.40 mm (< 10 mm limit), tangent projection
  norm 0.562 (> 0.2 minimum). The estimated normal came out dominated by
  `+Z` (consistent with a horizontal top surface observed from above).
* **35.1/35.2 synthetic plane / normal-sign test**: against the known flat
  grid (ground-truth normal `(0,0,1)`, camera above at `(0,0,0.5)`), the
  estimated normal, corrected surface point, and tangent projection all
  matched the analytic expectation to within floating-point noise (plane
  RMS residual `1.6e-7` m, eigenvalues `[6.5e-8, 2.17e-4, 2.17e-4]` --
  exactly the doubly-degenerate-in-plane / near-zero-normal-eigenvalue
  signature of an exact plane).
* **35.5 tool-transform test**: with `probe_tool_length_m=0` (the current
  default), `/target_end_effector_pose_candidate` was numerically identical
  to `/target_probe_pose_candidate` (as expected, since `E_T_P` reduces to
  the identity transform at zero length). Re-run with
  `probe_tool_length_m=0.05`: the flange pose came out at exactly
  `probe_pose_position + 0.05 * n_out` (`z=0.500` vs. the probe pose's
  `z=0.450`, matching to 6 decimal places), confirming both the sign and
  magnitude of the `B_T_E,target = B_T_P,target * (E_T_P)^-1` conversion.
* **Rejection paths**: a click 8.4 m from any surface point was rejected
  (state unchanged, reason reported); a click with `frame_id="world"` was
  rejected (state unchanged, reason reported).
* **Reset**: cleared the `POSE_READY` candidate and returned to
  `WAIT_TARGET` with an explicit invalidation message on
  `/neck_target_pose/result`.
* **New-cloud invalidation**: triggering a fresh Module 1 reset+capture
  while Module 2 was in `POSE_READY` automatically cleared selections and
  returned Module 2 to `WAIT_TARGET`, confirming section 35.8's requirement
  without any manual reset.

Not exercised in this session:

* **35.3 head-foot order test** -- swapping the head/foot clicks to confirm
  the long axis reverses; not done here but the logic is a direct
  `p_head - p_foot` with no special-casing, so this follows mechanically
  from the formula (and from the 35.1/35.2 result above, which already
  confirms the sign chain up to the normal).
* **35.4 tangent projection test with a non-zero normal component** -- the
  synthetic grid used above has the head-foot line already exactly in the
  tangent plane (`tangent_projection_norm=1`), so the projection step was
  exercised but not on a case where it removes a genuine out-of-plane
  component.
* **35.6 RViz manual selection test against a real phantom** -- needs an
  actual neck phantom and interactive RViz clicking; only scripted
  `/clicked_point` publications were used here (against both the real
  Gazebo/D435 scene and the synthetic grid).
