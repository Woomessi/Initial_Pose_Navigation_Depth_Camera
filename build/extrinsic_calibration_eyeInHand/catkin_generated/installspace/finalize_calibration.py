#!/usr/bin/env python2
from __future__ import division, print_function

"""Section 21/30: computes the calibration through easy_handeye (eye-on-hand
mode), then saves H_T_C (and its inverse) with full provenance metadata.

For eye_on_hand=true, easy_handeye's handeye_server labels the computed
transform's header.frame_id as `robot_effector_frame` (the selected hand
frame H) and child_frame_id as `tracking_base_frame` (the D455 color
optical frame C) -- see easy_handeye/src/easy_handeye/handeye_robot.py.
This is the opposite of the eye-to-hand package, where the result is
anchored to robot_base_frame instead.

Usage:
    rosrun extrinsic_calibration_eyeInHand finalize_calibration.py \
        _session_dir:=~/extrinsic_calibration_eye_in_hand_sessions/session_20260710_120000
"""

import numpy as np
import rospy
from std_srvs.srv import Empty

from easy_handeye_msgs.srv import ComputeCalibration

from extrinsic_calibration_eyeInHand.config import Config
from extrinsic_calibration_eyeInHand.sample_io import SessionRecorder
from extrinsic_calibration_eyeInHand.transforms import compose
from extrinsic_calibration_eyeInHand import report as report_mod
from extrinsic_calibration_eyeInHand import utils


def main():
    rospy.init_node('finalize_calibration', anonymous=True)
    config = Config.load_for_node()
    session_dir = rospy.get_param('~session_dir')
    namespace = rospy.get_param(
        '~easy_handeye_namespace',
        # easy_handeye's own calibrate.launch always appends '_eye_on_hand'
        # (never '_eye_in_hand') to namespace_prefix when eye_on_hand:=true --
        # match it exactly or compute_calibration/save_calibration will
        # silently target the wrong (nonexistent) namespace.
        '/%s_eye_on_hand' % config['output']['easy_handeye_namespace_prefix'])

    compute_srv = rospy.ServiceProxy(namespace + '/compute_calibration', ComputeCalibration)
    save_srv = rospy.ServiceProxy(namespace + '/save_calibration', Empty)

    rospy.wait_for_service(namespace + '/compute_calibration', timeout=10.0)
    resp = compute_srv()
    if not resp.valid:
        rospy.logerr('finalize_calibration: easy_handeye reported no valid calibration '
                     '(need at least 2-3 geometrically diverse samples)')
        return
    if not resp.calibration.eye_on_hand:
        rospy.logerr('finalize_calibration: easy_handeye namespace %s was NOT configured with '
                     'eye_on_hand=true -- refusing to save it as an H_T_C eye-in-hand result. '
                     'Check the namespace_prefix / calibrate_eye_in_hand.launch arguments.',
                     namespace)
        return

    tr = resp.calibration.transform.transform.translation
    rot = resp.calibration.transform.transform.rotation
    h_t_c = compose((tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w))
    hand_frame = resp.calibration.transform.header.frame_id
    color_optical_frame = resp.calibration.transform.child_frame_id

    save_srv()
    rospy.loginfo('finalize_calibration: easy_handeye calibration saved to ~/.ros/easy_handeye/')

    recorder = SessionRecorder.load(session_dir)
    active = recorder.active_samples()
    excluded = [s.index for s in recorder.samples if s.accepted and not s.active]
    rmse_values = [s.reprojection_stats['rmse_px'] for s in active
                  if s.reprojection_stats and 'rmse_px' in s.reprojection_stats]
    mean_rmse = float(np.mean(rmse_values)) if rmse_values else None

    metadata = {
        'algorithm': 'Tsai-Lenz (ViSP visp_hand2eye_calibration, via easy_handeye eye-on-hand)',
        'robot_base_frame': config['frames']['robot_base_frame'],
        'hand_frame': hand_frame,
        'color_optical_frame': color_optical_frame,
        'checkerboard_frame': config['frames']['checkerboard_frame'],
        'robot_moving_frame': config['robot_moving_frame'],
        'robot_moving_frame_id': config.robot_moving_frame_name,
        'robot_moving_pose_topic': config.robot_moving_pose_topic,
        'num_samples': len(active),
        'samples_excluded': excluded,
        'mean_reprojection_rmse_px': mean_rmse,
        'checkerboard_inner_corners': [config['checkerboard']['inner_corners_x'],
                                       config['checkerboard']['inner_corners_y']],
        'checkerboard_square_size_m': config['checkerboard']['square_size_m'],
        'session_dir': session_dir,
    }

    output_dir = rospy.get_param('~output_dir', session_dir)
    yaml_path, txt_path = report_mod.save_calibration_result(output_dir, h_t_c, metadata)

    rospy.loginfo('finalize_calibration: wrote %s and %s', yaml_path, txt_path)
    print(report_mod.render_text_report(utils.load_yaml(yaml_path)))


if __name__ == '__main__':
    main()
