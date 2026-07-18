# Camera Calibration Pipeline — Summary (Intrinsic + Extrinsic Eye-in-Hand)

Two independent packages in `initial_location_ws/src`, run in sequence against
the Intel RealSense D455 mounted on the robot:

```
intrinsic_validation                  extrinsic_calibration_eyeInHand
(initial_location_ws)          -->    (initial_location_ws)
"is the factory K/D good enough?"     "compute H_T_C (hand -> camera)"
```

`intrinsic_validation` never writes to the camera; it only decides whether
the factory intrinsics are trustworthy enough to use as the basis for the
extrinsic (hand-eye) calibration that follows.

## Flowchart

```mermaid
flowchart LR
    A(["Start D455 color stream\nroslaunch fast_launch realsense.launch"]) --> B(["Intrinsic Validation\nvalidate_intrinsics.launch"])
    B -->|Pass/Warning| C(["One-time setup + pre-checks\ninspect_pose_topic.py\ncheck_ee_tooltip_consistency.py"])
    B -->|Fail| B
    C --> D(["Physical mounting\ncamera on robot, board fixed in world"])
    D --> E(["Extrinsic calibration\ncalibrate_eye_in_hand.launch\n25-35 stable poses -> finalize_calibration.py"])
    E --> F(["H_T_C result + report\n(+ C_T_H inverse)"])
    F --> G(["Holdout validation\nvalidate_holdout.launch\nholdout_validation_node.py"])
    G -->|Pass| H(["Publish static TF H -> C\npublish_calibration.launch"])
    G -->|Warning/Fail| E
```

<details>
<summary>Detailed flowchart (steps, scripts, and outputs)</summary>

```mermaid
flowchart TD
    subgraph M1["intrinsic_validation"]
        A0["catkin_make --pkg intrinsic_validation\nsource devel/setup.bash"] --> A1["roslaunch intrinsic_validation validate_intrinsics.launch"]
        A1 --> A2["Live window:\nSPACE/c capture, o ordering check,\nu undistort preview, q/ESC stop"]
        A2 -->|"30-40 diverse images\n(position/distance/tilt/size)"| A2
        A2 -->|q/ESC| A3["Analysis: per-corner residuals,\ncoverage grid, optional independent\ncalibration holdout comparison"]
        A3 --> A4(["Pass / Warning / Fail report\nfinal_report.txt, summary.yaml,\ncamera_info.yaml, plots/"])
        A4 -.->|"2nd session, same rig"| A5["rosrun intrinsic_validation\ncompare_repeatability.py sessionA sessionB"]
    end

    A4 -->|"factory K/D trusted"| B0

    subgraph M2["extrinsic_calibration_eyeInHand"]
        B0["sudo apt-get install ros-kinetic-visp-hand2eye-calibration\ncatkin_make --pkg extrinsic_calibration_eyeInHand\nsource env.sh"] --> B1["Pre-checks:\ninspect_pose_topic.py (end_effector, tooltip)\ncheck_ee_tooltip_consistency.py"]
        B1 --> B2["Edit config/default.yaml:\nrobot_moving_frame, position_unit,\ncheckerboard geometry"]
        B2 --> B3["Mount D455 on robot;\nmount checkerboard on FIXED external stand"]
        B3 --> B4["roslaunch calibrate_eye_in_hand.launch\nrobot_moving_frame:=... robot_base_frame:=...\ntracking_base_frame:=camera_color_optical_frame"]
        B4 --> B5["pose_to_tf adapter + checkerboard_detector\n+ sample_recorder_node + easy_handeye (eye_on_hand:=true)"]
        B5 -->|"stop robot at each of\n25-35 viewpoints; auto-capture\nafter settle_time_s stability"| B5
        B5 -.->|manual override| B5m["rosservice call .../capture_sample\n.../remove_sample, /clear_samples, /save_session"]
        B5 -->|"min_samples reached"| B6["rosrun finalize_calibration.py\n_session_dir:=<dir>"]
        B6 --> B7(["H_T_C + C_T_H\nresult.yaml + report.txt"])
        B7 --> B8["Inspect in RViz:\ncamera frame tracks hand frame,\nboard stays fixed in world"]
        B8 --> B9["roslaunch validate_holdout.launch\ncalibration_file:=result.yaml\n+ rosrun holdout_validation_node.py"]
        B9 --> B10["8-12 new poses:\nworld-consistency RMSE (B_T_G)\n+ camera-vision loop check"]
        B10 --> B11(["Pass / Warning / Fail\nmerged into result.yaml's validation key"])
        B11 -.->|"2nd run, or E vs T"| B12["rosrun compare_calibrations.py\nrunA/result.yaml runB/result.yaml"]
        B11 -->|Pass| B13["roslaunch publish_calibration.launch\ncalibration_file:=result.yaml"]
        B13 --> B14(["Static TF: H -> camera_color_optical_frame\n(B -> H supplied elsewhere; TF composes B -> C)"])
    end
```

</details>

## 1. Intrinsic validation (`intrinsic_validation`)

Validates the D455's factory color-camera intrinsics via checkerboard PnP
reprojection error; never recalibrates or writes to the camera.

**Build**

```bash
cd /home/wu/Documents/project/ROS/initial_location_ws
catkin_make --pkg intrinsic_validation
source devel/setup.bash
```

**Run**

```bash
roslaunch fast_launch realsense.launch          # start the D455 color stream
roslaunch intrinsic_validation validate_intrinsics.launch
```

In the live OpenCV window: `SPACE`/`c` to capture, `o` to confirm the
corner-ordering convention, `u` for a qualitative undistort preview, `q`/`ESC`
to stop and generate the report. Collect 30-40 images varying position,
distance, tilt and board size in frame.

**Repeatability check** (second independent session, same physically fixed
camera):

```bash
rosrun intrinsic_validation compare_repeatability.py \
    ~/intrinsic_validation_sessions/session_A ~/intrinsic_validation_sessions/session_B
```

**Key `config/default.yaml` parameters**

| Key | Default | Meaning |
|---|---|---|
| `ros.color_image_topic` / `color_info_topic` | `/camera/color/image_raw`, `/camera/color/camera_info` | D455 color topics |
| `checkerboard.inner_corners_x/y` | `12` / `9` | inner-corner count, not squares |
| `checkerboard.square_size_m` | `0.013` | measured, not nominal |
| `acquisition.min/max_accepted_images` | `30` / `40` | dataset size |
| `acceptance_criteria.pass_rmse_px` / `fail_rmse_px` | `0.8` / `1.2` | Pass/Warning/Fail thresholds |
| `independent_calibration.enabled` | `true` | optional holdout calibration diagnostic |
| `output.base_directory` | `~/intrinsic_validation_sessions` | session output root |

Outputs land in `~/intrinsic_validation_sessions/session_<timestamp>/`:
`final_report.txt`, `summary.yaml`/`.json`, per-corner/per-frame CSVs, plots,
and `camera_info.yaml`.

## 2. Extrinsic eye-in-hand calibration (`extrinsic_calibration_eyeInHand`)

Computes `H_T_C`: the pose of the D455 color optical frame relative to the
robot hand frame it is rigidly mounted to (end-effector or tooltip). The
checkerboard is fixed in the world; the robot moves the camera around it —
the mirror image of the eye-to-hand case.

**One-time setup**

```bash
sudo apt-get install ros-kinetic-visp-hand2eye-calibration
cd /home/wu/Documents/project/ROS/initial_location_ws
catkin_make --pkg easy_handeye_msgs easy_handeye rqt_easy_handeye extrinsic_calibration_eyeInHand
source /home/wu/Documents/project/ROS/initial_location_ws/src/extrinsic_calibration_eyeInHand/env.sh
```

**Pre-checks** (before trusting any config edits)

```bash
rosrun extrinsic_calibration_eyeInHand inspect_pose_topic.py /cartesian_position/pose/end_effector
rosrun extrinsic_calibration_eyeInHand inspect_pose_topic.py /cartesian_position/pose/tooltip
rosrun extrinsic_calibration_eyeInHand check_ee_tooltip_consistency.py
```

Then edit `config/default.yaml`: `pose_adapter.position_unit`,
`robot_moving_frame` (`end_effector` or `tooltip`), robot base TF frame name,
and checkerboard geometry.

**Physical mounting**: D455 rigid on the robot; checkerboard rigid on a
fixed external stand — never move either once sampling starts.

**Run calibration**

```bash
roslaunch fast_launch realsense.launch
roslaunch extrinsic_calibration_eyeInHand calibrate_eye_in_hand.launch \
    robot_moving_frame:=end_effector \
    robot_base_frame:=base_link \
    tracking_base_frame:=camera_color_optical_frame
```

Move the robot through 25-35 diverse, fully-stopped viewpoints; the sample
recorder auto-captures once robot + checkerboard pose are both stable and
rejects near-duplicates. Manual controls:

```bash
rosservice call /sample_recorder_node/capture_sample
rosservice call /sample_recorder_node/remove_sample "sample_index: 0"
rosservice call /sample_recorder_node/clear_samples
rosservice call /sample_recorder_node/save_session
```

**Finalize**

```bash
rosrun extrinsic_calibration_eyeInHand finalize_calibration.py \
    _session_dir:=<session directory>
```

Writes `extrinsic_calibration_eye_in_hand_result.yaml` (`H_T_C` and its
inverse `C_T_H`) and a report. Verify in RViz that the camera frame tracks
the moving hand frame and the reconstructed board stays fixed.

**Holdout validation** (8-12 new poses)

```bash
roslaunch extrinsic_calibration_eyeInHand validate_holdout.launch \
    calibration_file:=/path/to/extrinsic_calibration_eye_in_hand_result.yaml \
    robot_moving_frame:=end_effector
rosrun extrinsic_calibration_eyeInHand holdout_validation_node.py \
    _calibration_file:=/path/to/extrinsic_calibration_eye_in_hand_result.yaml
```

Classifies Pass/Warning/Fail and merges the verdict into the result YAML's
`validation` key.

**Repeatability / end-effector-vs-tooltip comparison**

```bash
rosrun extrinsic_calibration_eyeInHand compare_calibrations.py \
    calibration_run_A/extrinsic_calibration_eye_in_hand_result.yaml \
    calibration_run_B/extrinsic_calibration_eye_in_hand_result.yaml
```

**Publish for normal operation**

```bash
roslaunch extrinsic_calibration_eyeInHand publish_calibration.launch \
    calibration_file:=/path/to/extrinsic_calibration_eye_in_hand_result.yaml
```

Publishes only the static `H -> camera_color_optical_frame` edge (never
`B -> C`, since the camera moves with the robot); TF composes the live
`B -> H -> C` chain using the robot driver's existing `B -> H` edge.

**Key `config/default.yaml` parameters**

| Key | Default | Meaning |
|---|---|---|
| `ros.end_effector_pose_topic` / `tooltip_pose_topic` | `/cartesian_position/pose/end_effector`, `/tooltip` | robot pose sources |
| `frames.robot_base_frame` / `checkerboard_frame` | `base_link`, `checkerboard` | TF frame names |
| `robot_moving_frame` | `end_effector` | which hand frame carries the camera → becomes `H` |
| `checkerboard.inner_corners_x/y`, `square_size_m` | `12`/`9`, `0.013` | board geometry (verify against physical board) |
| `reprojection.usable_rmse_px` / `reject_rmse_px` | `0.8` / `1.0` | per-sample gating |
| `stability.settle_time_s` | `1.0` | dwell time before auto-capture |
| `duplicate_rejection.translation_thresh_m` / `rotation_thresh_deg` | `0.015` / `4.0` | near-duplicate pose rejection |
| `acquisition.min_samples` / `max_samples` | `25` / `35` | dataset size |
| `holdout.min_holdout_samples` | `8` | minimum holdout poses |
| `acceptance_criteria.pass_translation_mm` / `pass_rotation_deg` | `3.0` / `0.5` | holdout Pass thresholds |
| `output.base_directory` | `~/extrinsic_calibration_eye_in_hand_sessions` | session output root |

## Recalibration trigger

Repeat the extrinsic procedure if the D455 mount, the checkerboard, its
stand, or the robot base are moved or impacted. A plain ROS/robot restart
with nothing physically disturbed does not require recalibration.
