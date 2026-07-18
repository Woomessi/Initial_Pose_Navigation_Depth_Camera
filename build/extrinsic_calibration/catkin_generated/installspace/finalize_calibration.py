#!/usr/bin/env python2
from __future__ import division, print_function

"""Section 21/30: computes the calibration through easy_handeye, then saves
B_T_C (and its inverse) with full provenance metadata.

Usage:
    rosrun extrinsic_calibration finalize_calibration.py \
        _session_dir:=~/extrinsic_calibration_sessions/session_20260710_120000
"""

import numpy as np
import rospy
from std_srvs.srv import Empty

from easy_handeye_msgs.srv import ComputeCalibration

from extrinsic_calibration.config import Config
from extrinsic_calibration.sample_io import SessionRecorder
from extrinsic_calibration.transforms import compose
from extrinsic_calibration import report as report_mod
from extrinsic_calibration import utils


def main():
    rospy.init_node('finalize_calibration', anonymous=True)
    config = Config.load_for_node()
    session_dir = rospy.get_param('~session_dir')
    namespace = rospy.get_param(
        '~easy_handeye_namespace',
        '/%s_eye_on_base' % config['output']['easy_handeye_namespace_prefix'])

    compute_srv = rospy.ServiceProxy(namespace + '/compute_calibration', ComputeCalibration)
    save_srv = rospy.ServiceProxy(namespace + '/save_calibration', Empty)

    rospy.wait_for_service(namespace + '/compute_calibration', timeout=10.0)
    resp = compute_srv()
    if not resp.valid:
        rospy.logerr('finalize_calibration: easy_handeye reported no valid calibration '
                     '(need at least 2-3 geometrically diverse samples)')
        return

    tr = resp.calibration.transform.transform.translation
    rot = resp.calibration.transform.transform.rotation
    b_t_c = compose((tr.x, tr.y, tr.z), (rot.x, rot.y, rot.z, rot.w))
    robot_base_frame = resp.calibration.transform.header.frame_id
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
        'algorithm': 'Tsai-Lenz (ViSP visp_hand2eye_calibration, via easy_handeye eye-on-base)',
        'robot_base_frame': robot_base_frame,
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
    yaml_path, txt_path = report_mod.save_calibration_result(output_dir, b_t_c, metadata)

    rospy.loginfo('finalize_calibration: wrote %s and %s', yaml_path, txt_path)
    print(report_mod.render_text_report(utils.load_yaml(yaml_path)))


if __name__ == '__main__':
    main()
