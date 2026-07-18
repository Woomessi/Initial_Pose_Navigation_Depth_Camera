#!/usr/bin/env python2
from __future__ import division, print_function

"""Sections 22-26: independent holdout validation.

Loads a saved H_T_C, collects >= holdout.min_holdout_samples poses that
were NOT used for calibration (stop-and-sample, same stability gating as
sample_recorder_node), computes the checkerboard WORLD-consistency (section
23-24 -- the checkerboard is fixed to a stand, so its pose in the robot
BASE frame should be constant across poses) and the camera-frame
robot-vision loop consistency (section 25), then classifies Pass/Warning/
Fail (section 26) and writes a report.

Usage:
    rosrun extrinsic_calibration_eyeInHand holdout_validation_node.py \
        _calibration_file:=/path/to/extrinsic_calibration_eye_in_hand_result.yaml
"""

import os

import numpy as np
import rospy
import tf2_ros
from sensor_msgs.msg import CameraInfo

from extrinsic_calibration_eyeInHand.config import Config
from extrinsic_calibration_eyeInHand import utils
from extrinsic_calibration_eyeInHand.stability import StabilityBuffer
from extrinsic_calibration_eyeInHand.transforms import compose
from extrinsic_calibration_eyeInHand import validation
from extrinsic_calibration_eyeInHand import report as report_mod


def _tf_to_matrix(transform):
    t = transform.translation
    q = transform.rotation
    return compose((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))


class HoldoutValidator(object):
    def __init__(self, config, robot_base_frame, hand_frame, checkerboard_frame):
        self.config = config
        self.robot_base_frame = robot_base_frame
        self.hand_frame = hand_frame
        self.checkerboard_frame = checkerboard_frame
        self.color_optical_frame = None

        st = config['stability']
        self.robot_stability = StabilityBuffer(
            st['window_size'], st['robot_translation_thresh_m'], st['robot_rotation_thresh_deg'])
        self.visual_stability = StabilityBuffer(
            st['window_size'], st['visual_translation_thresh_m'], st['visual_rotation_thresh_deg'])

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        rospy.Subscriber(config['ros']['color_info_topic'], CameraInfo, self._info_cb, queue_size=1)
        rospy.Timer(rospy.Duration(0.05), self._tick)

        self.holdout_samples = []  # list of (robot_T, checkerboard_T, distance_m, tilt_deg)

    def _info_cb(self, msg):
        if self.color_optical_frame is None:
            self.color_optical_frame = msg.header.frame_id

    def _tick(self, _event):
        now = rospy.Time(0)
        try:
            robot_tf = self.tf_buffer.lookup_transform(self.robot_base_frame, self.hand_frame, now)
            self.robot_stability.push(_tf_to_matrix(robot_tf.transform), robot_tf.header.stamp)
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
            self.robot_stability.clear()
        if self.color_optical_frame is not None:
            try:
                board_tf = self.tf_buffer.lookup_transform(
                    self.color_optical_frame, self.checkerboard_frame, now)
                self.visual_stability.push(_tf_to_matrix(board_tf.transform), board_tf.header.stamp)
            except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
                self.visual_stability.clear()

    def try_capture(self):
        robot_eval = self.robot_stability.evaluate()
        visual_eval = self.visual_stability.evaluate()
        if not (robot_eval['stable'] and visual_eval['stable']):
            return None, robot_eval, visual_eval
        robot_T = robot_eval['reference_transform']
        board_T = visual_eval['reference_transform']
        distance_m = float(np.linalg.norm(board_T[:3, 3]))
        board_normal_cam = board_T[:3, :3].dot(np.array([0.0, 0.0, 1.0]))
        tilt_deg = float(np.degrees(np.arccos(
            np.clip(abs(board_normal_cam[2]) / (np.linalg.norm(board_normal_cam) + 1e-12), -1.0, 1.0))))
        sample = (robot_T, board_T, distance_m, tilt_deg)
        self.holdout_samples.append(sample)
        return sample, robot_eval, visual_eval


def main():
    rospy.init_node('holdout_validation_node', anonymous=True)
    config = Config.load_for_node()
    calibration_file = rospy.get_param('~calibration_file')

    calib = utils.load_yaml(calibration_file)
    h_t_c = np.asarray(calib['H_T_C']['matrix_4x4'], dtype=np.float64)
    robot_base_frame = calib.get('robot_base_frame') or config['frames']['robot_base_frame']
    hand_frame = calib['H_T_C']['parent_frame'] or config.robot_moving_frame_name
    checkerboard_frame = config['frames']['checkerboard_frame']

    validator = HoldoutValidator(config, robot_base_frame, hand_frame, checkerboard_frame)
    rospy.sleep(1.0)

    print('')
    print('Loaded H_T_C from %s' % calibration_file)
    print('Move the robot (carrying the camera) to a NEW pose (not used for calibration),')
    print('stop, wait for the checkerboard and robot pose to settle, then press ENTER to')
    print('attempt a capture. Collect at least %d holdout poses, then Ctrl-C to compute the '
          'report.' % config['holdout']['min_holdout_samples'])
    print('')

    try:
        while not rospy.is_shutdown():
            try:
                raw_input('ENTER to attempt holdout capture #%d... ' % (len(validator.holdout_samples) + 1))
            except NameError:
                input('ENTER to attempt holdout capture #%d... ' % (len(validator.holdout_samples) + 1))
            sample, robot_eval, visual_eval = validator.try_capture()
            if sample is None:
                print('  Not stable yet: robot_stable=%s visual_stable=%s (reasons: %s / %s)' % (
                    robot_eval['stable'], visual_eval['stable'],
                    robot_eval['reason'], visual_eval['reason']))
                continue
            print('  Captured holdout sample #%d (distance=%.3f m, tilt=%.1f deg)' % (
                len(validator.holdout_samples), sample[2], sample[3]))
    except KeyboardInterrupt:
        pass

    n = len(validator.holdout_samples)
    print('')
    print('Collected %d holdout samples.' % n)
    if n < 2:
        print('Need at least 2 samples to compute a consistency report; aborting.')
        return

    robot_transforms = [s[0] for s in validator.holdout_samples]
    board_transforms = [s[1] for s in validator.holdout_samples]
    distances = [s[2] for s in validator.holdout_samples]
    tilts = [s[3] for s in validator.holdout_samples]

    world_transforms = [
        validation.world_checkerboard_transform(rt, h_t_c, bt) for rt, bt in zip(robot_transforms, board_transforms)]
    world_report = validation.world_consistency_report(world_transforms)
    loop_report = validation.robot_vision_loop_consistency(
        robot_transforms, board_transforms, h_t_c, world_report['mean_transform'],
        checkerboard_distances_m=distances, checkerboard_tilts_deg=tilts)

    metrics = {
        'num_calibration_samples': calib.get('num_samples', 0),
        'num_holdout_samples': n,
        'calibration_reprojection_rmse_px': calib.get('mean_reprojection_rmse_px'),
        'holdout_translation_rmse_mm': world_report['translation_rmse_m'] * 1000.0,
        'holdout_rotation_rmse_deg': world_report['rotation_rmse_deg'],
    }
    verdict, reasons = report_mod.classify_calibration(metrics, config)

    print('')
    print('Holdout checkerboard world-consistency RMSE: %.3f mm translation, %.4f deg rotation' % (
        metrics['holdout_translation_rmse_mm'], metrics['holdout_rotation_rmse_deg']))
    print('Robot-vision loop RMSE (camera frame): %.3f mm translation, %.4f deg rotation' % (
        loop_report['translation_rmse_m'] * 1000.0, loop_report['rotation_rmse_deg']))
    print('Verdict: %s' % verdict)
    for r in reasons:
        print('  - %s' % r)

    out_dir = os.path.dirname(os.path.abspath(calibration_file))
    world_report.pop('mean_transform', None)
    out_data = {
        'metrics': metrics,
        'verdict': verdict,
        'reasons': reasons,
        'checkerboard_world_consistency': world_report,
        'robot_vision_loop_consistency': loop_report,
    }
    out_path = os.path.join(out_dir, 'holdout_validation_report.yaml')
    utils.save_yaml(out_path, out_data)
    print('')
    print('Report written to %s' % out_path)

    # Merge a compact summary into the calibration YAML itself so that
    # finalize_calibration's report and compare_calibrations.py (section 28/29)
    # can see the validation verdict without opening a second file.
    calib['validation'] = {
        'verdict': verdict,
        'reasons': reasons,
        'translation_rmse_mm': metrics['holdout_translation_rmse_mm'],
        'rotation_rmse_deg': metrics['holdout_rotation_rmse_deg'],
        'num_holdout_samples': n,
        'report_file': out_path,
    }
    utils.save_yaml(calibration_file, calib)
    print('Updated %s with the validation summary.' % calibration_file)


if __name__ == '__main__':
    main()
