#!/usr/bin/env python2
from __future__ import division, print_function

"""Sections 11-14: checkerboard detection, C_T_G pose estimation,
reprojection-error quality check, and TF publication.

Publishes:
  * TF: <color optical frame> -> <checkerboard frame> = C_T_G, using the
    image timestamp, ONLY for accepted detections (section 13). When
    detection fails, publication simply stops -- no stale pose is kept
    alive.
  * ~status (std_msgs/String, YAML-encoded): accepted/rejected + full
    per-frame metadata, so the sample recorder and holdout tool never have
    to re-implement detection.
  * ~annotated_image (sensor_msgs/Image): live visualisation overlay.

Identical to the eye-to-hand package's detector: the camera always
estimates the checkerboard's pose relative to ITSELF, whether or not the
camera is the object that is physically moving (section 12). Here the
checkerboard is mounted on a FIXED external stand rather than on the robot,
but detection/pose-estimation do not need to know that.
"""

import time

import cv2
import numpy as np
import rospy
import tf2_ros
import yaml
import geometry_msgs.msg
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from extrinsic_calibration_eyeInHand.config import Config
from extrinsic_calibration_eyeInHand.checkerboard_model import (
    build_object_points, pattern_size, detect_checkerboard, draw_ordering_debug,
    coverage_fraction)
from extrinsic_calibration_eyeInHand.pose_estimation import (
    estimate_pose, reproject_corners, reprojection_statistics, classify_reprojection)
from extrinsic_calibration_eyeInHand.image_quality import ImageQualityEvaluator
from extrinsic_calibration_eyeInHand.transforms import rvec_tvec_to_matrix, decompose, relative_transform_error


class CheckerboardDetectorNode(object):
    def __init__(self, config):
        self.config = config
        self.checkerboard_frame = config['frames']['checkerboard_frame']
        self.object_points = build_object_points(
            config['checkerboard']['inner_corners_x'],
            config['checkerboard']['inner_corners_y'],
            config['checkerboard']['square_size_m'])
        self.pattern_size = pattern_size(config)
        self.quality_evaluator = ImageQualityEvaluator(config)

        self.bridge = CvBridge()
        self.camera_matrix = None
        self.dist_coeffs = None
        self.color_optical_frame = None
        self.image_size = None

        self.broadcaster = tf2_ros.TransformBroadcaster()
        self.status_pub = rospy.Publisher('~status', String, queue_size=5)
        self.annotated_pub = rospy.Publisher('~annotated_image', Image, queue_size=1)

        self._last_accepted_transform = None
        self._show_window = rospy.get_param('~show_debug_window', True)

        self._info_sub = rospy.Subscriber(
            config['ros']['color_info_topic'], CameraInfo, self._info_cb, queue_size=1)
        self._image_sub = rospy.Subscriber(
            config['ros']['color_image_topic'], Image, self._image_cb, queue_size=1)

    def _info_cb(self, msg):
        self.camera_matrix = np.asarray(msg.K, dtype=np.float64).reshape(3, 3)
        self.dist_coeffs = np.asarray(msg.D, dtype=np.float64).reshape(-1, 1)
        self.image_size = (msg.width, msg.height)
        if self.color_optical_frame is None:
            # Section 10: never assume the frame name; use exactly what the
            # active D455 node publishes.
            self.color_optical_frame = msg.header.frame_id
            rospy.loginfo(
                "checkerboard_detector_node: using color optical frame '%s' from CameraInfo",
                self.color_optical_frame)

    def _image_cb(self, msg):
        if self.camera_matrix is None:
            rospy.logwarn_throttle(5.0, 'checkerboard_detector_node: waiting for CameraInfo...')
            return
        if msg.width != self.image_size[0] or msg.height != self.image_size[1]:
            rospy.logwarn_throttle(
                5.0, ('checkerboard_detector_node: image size %dx%d does not match '
                      'CameraInfo %dx%d') %
                (msg.width, msg.height, self.image_size[0], self.image_size[1]))
            return

        try:
            color = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as exc:
            rospy.logwarn_throttle(5.0, 'cv_bridge conversion failed: %s' % exc)
            return
        gray = cv2.cvtColor(color, cv2.COLOR_BGR2GRAY)

        status = {'stamp': msg.header.stamp.to_sec(), 'accepted': False, 'reason': None}
        annotated = color

        detection = detect_checkerboard(gray, self.config)
        if not detection.found:
            status['reason'] = detection.reason
            self._publish_status(status)
            self._publish_annotated(annotated, msg.header, status)
            return

        corners = detection.corners
        annotated = draw_ordering_debug(color, corners, self.pattern_size)

        quality = self.quality_evaluator.evaluate(gray, corners)
        status['image_quality'] = quality
        if not quality['acceptable']:
            status['reason'] = 'poor_image_quality'
            self._publish_status(status)
            self._publish_annotated(annotated, msg.header, status)
            return

        pose = estimate_pose(self.object_points, corners, self.camera_matrix, self.dist_coeffs)
        if not pose.success:
            status['reason'] = pose.reason
            self._publish_status(status)
            self._publish_annotated(annotated, msg.header, status)
            return

        reprojected = reproject_corners(
            self.object_points, pose.rvec, pose.tvec, self.camera_matrix, self.dist_coeffs)
        stats = reprojection_statistics(corners, reprojected)
        tier = classify_reprojection(stats['rmse_px'], self.config)
        status['reprojection'] = stats
        status['reprojection_tier'] = tier

        c_t_g = rvec_tvec_to_matrix(pose.rvec, pose.tvec)
        distance_m = float(np.linalg.norm(c_t_g[:3, 3]))
        board_normal_cam = c_t_g[:3, :3].dot(np.array([0.0, 0.0, 1.0]))
        cos_tilt = np.clip(abs(board_normal_cam[2]) / (np.linalg.norm(board_normal_cam) + 1e-12), -1.0, 1.0)
        tilt_deg = float(np.degrees(np.arccos(cos_tilt)))
        centre = corners.mean(axis=0)
        cov = coverage_fraction(corners, gray.shape)

        status['distance_m'] = distance_m
        status['tilt_deg'] = tilt_deg
        status['centre_px'] = (float(centre[0]), float(centre[1]))
        status['coverage_fraction'] = float(cov)

        if tier == 'reject':
            status['reason'] = 'reprojection_error_too_high'
            self._publish_status(status)
            self._publish_annotated(annotated, msg.header, status)
            return

        abrupt = False
        if self._last_accepted_transform is not None:
            t_err, r_err = relative_transform_error(self._last_accepted_transform, c_t_g)
            # A large frame-to-frame jump between two immediately consecutive
            # accepted detections most often means an ambiguous/incorrect PnP
            # solution rather than genuine camera motion; the authoritative
            # "robot was stationary yet the visual pose jumped" check is done
            # by the sample recorder, which also has the robot's TF (section 15).
            if t_err > 0.05 or r_err > 15.0:
                abrupt = True
        self._last_accepted_transform = c_t_g

        status['accepted'] = True
        status['abrupt_change_since_last_frame'] = abrupt
        translation, quaternion = decompose(c_t_g)
        status['c_t_g_translation'] = list(translation)
        status['c_t_g_quaternion'] = list(quaternion)

        tf_msg = geometry_msgs.msg.TransformStamped()
        tf_msg.header.stamp = msg.header.stamp
        tf_msg.header.frame_id = self.color_optical_frame
        tf_msg.child_frame_id = self.checkerboard_frame
        tf_msg.transform.translation.x = translation[0]
        tf_msg.transform.translation.y = translation[1]
        tf_msg.transform.translation.z = translation[2]
        tf_msg.transform.rotation.x = quaternion[0]
        tf_msg.transform.rotation.y = quaternion[1]
        tf_msg.transform.rotation.z = quaternion[2]
        tf_msg.transform.rotation.w = quaternion[3]
        self.broadcaster.sendTransform(tf_msg)

        self._draw_overlay(annotated, status)
        self._publish_status(status)
        self._publish_annotated(annotated, msg.header, status)

    def _draw_overlay(self, image, status):
        lines = [
            'detected: yes  tier=%s  RMSE=%.3fpx' % (
                status.get('reprojection_tier'), status.get('reprojection', {}).get('rmse_px', float('nan'))),
            'distance=%.3fm  tilt=%.1fdeg  coverage=%.1f%%' % (
                status.get('distance_m', float('nan')), status.get('tilt_deg', float('nan')),
                status.get('coverage_fraction', 0.0) * 100.0),
            'stable_visual_pose(single-frame)=%s' % (not status.get('abrupt_change_since_last_frame', False)),
        ]
        y = image.shape[0] - 15 * len(lines) - 5
        for line in lines:
            cv2.putText(image, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 255, 0), 1, cv2.LINE_AA)
            y += 15

    def _publish_status(self, status):
        self.status_pub.publish(String(data=yaml.safe_dump(status)))

    def _publish_annotated(self, image, header, status):
        if not status.get('accepted'):
            cv2.putText(image, 'detection: %s' % status.get('reason'), (10, 20),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 255), 1, cv2.LINE_AA)
        try:
            out_msg = self.bridge.cv2_to_imgmsg(image, encoding='bgr8')
            out_msg.header = header
            self.annotated_pub.publish(out_msg)
        except CvBridgeError as exc:
            rospy.logwarn_throttle(5.0, 'annotated image publish failed: %s' % exc)

        if self._show_window:
            try:
                cv2.imshow('checkerboard_detector', image)
                cv2.waitKey(1)
            except cv2.error:
                self._show_window = False
                rospy.logwarn('checkerboard_detector_node: no display available, disabling debug window')


def main():
    rospy.init_node('checkerboard_detector_node')
    config = Config.load_for_node()
    CheckerboardDetectorNode(config)
    rospy.spin()


if __name__ == '__main__':
    main()
