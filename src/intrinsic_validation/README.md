# intrinsic_validation

Validates whether the **factory intrinsic parameters** published by an Intel
RealSense D455 color camera are accurate enough for checkerboard pose
estimation and eye-to-hand calibration -- without ever writing to or
recalibrating the D455.

Implements the procedure in `intrinstic_val.txt`: manual checkerboard
capture, subpixel corner detection, per-frame PnP pose + reprojection error,
global/regional statistics, residual-pattern diagnostics, an optional
independent-calibration holdout comparison, and a Pass/Warning/Fail report.

Targets **Ubuntu 16.04 / ROS Kinetic / Python 2.7 / OpenCV 3.x**, matching
the `realsense-ros` (ROS1) package already vendored in this workspace
(`src/realsense-ros`).

## Build

```bash
cd /home/wu/Documents/project/ROS/initial_location_ws
catkin_make --pkg intrinsic_validation
source devel/setup.bash
```

## Run

1. Start the D455 color stream (already-running camera nodes are fine; this
   package only subscribes, it never launches or reconfigures the driver
   unless you opt in):

   ```bash
   roslaunch fast_launch realsense.launch
   # or: roslaunch intrinsic_validation validate_intrinsics.launch launch_camera:=true
   ```

2. Run the validator:

   ```bash
   roslaunch intrinsic_validation validate_intrinsics.launch
   ```

   Live window controls:
   - `SPACE` / `c` — attempt to capture the current frame as a validation image
   - `o` — show an ordering-check overlay (origin/X/Y/last corner) for the
     currently detected board; confirm the convention once before trusting
     the dataset (section 7)
   - `u` — optional qualitative undistort preview (never used to accept/reject)
   - `q` / `ESC` — stop capturing and generate the analysis + report

3. Collect 30-40 geometrically diverse images: vary position (centre, all
   four corners, all four edges), distance (near/medium/far), tilt
   (front-facing, +/- horizontal, +/- vertical, combined) and board size in
   frame. The on-screen status line and the `plots/coverage_grid.png` /
   `coverage_completeness` output flag under-covered regions.

4. Read the report in the session output directory (default
   `~/intrinsic_validation_sessions/session_<timestamp>/`):
   - `final_report.txt` — human-readable Pass/Warning/Fail summary
   - `summary.yaml` / `summary.json` — the same data, machine-readable
   - `per_corner_residuals.csv`, `per_frame_summary.csv`
   - `plots/coverage_grid.png`, `plots/residual_vectors.png`,
     `plots/error_histogram.png`, `plots/combined_corners.png`,
     `plots/rmse_ranking.png`
   - `images/accepted/`, `images/rejected/`, `images/annotated/`
   - `camera_info.yaml` — the exact factory `K`/`D`/`R`/`P` used for the session

## Repeatability (section 21)

Run a second, independent session (restart the camera node, keep it
mechanically fixed, use different checkerboard poses), then:

```bash
rosrun intrinsic_validation compare_repeatability.py \
    ~/intrinsic_validation_sessions/session_A ~/intrinsic_validation_sessions/session_B
```

It exits `0` when both sessions reach the same general conclusion, `2`
otherwise, and this repeatability result is what section 20's Fail
condition ("Results cannot be repeated with a second independently
collected dataset") refers to.

## Configuration

Every checkerboard/topic/threshold parameter is configurable in
`config/default.yaml` (loaded via the `config_file` launch arg) --
nothing is hard-coded in the Python modules. See `src/intrinsic_validation/config.py`
for the full default set and validation rules.

## What this package does NOT do

- It never writes to the D455 factory calibration.
- It never uses the depth stream, point clouds, robot poses or the
  eye-to-hand transform for the main color-intrinsics validation (section 3).
- The optional independent-calibration diagnostic (section 19) only ever
  produces a candidate model for comparison; the default recommendation is
  always to retain the factory intrinsics unless the evidence is decisive.
