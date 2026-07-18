#!/usr/bin/env python2
from __future__ import division, print_function

"""Section 7: robot pose-to-TF adapter.

Subscribes to ONE of the two configurable robot pose topics (whichever
frame the D455 is rigidly mounted to for this calibration run, section 5)
and republishes it as a TF transform, parent=robot_base_frame,
child=<end_effector|tooltip>_frame, without ever changing the
transformation direction (section 7's "Avoid changing the transformation
direction"). Identical to the eye-to-hand package's adapter: the robot
pose topics describe the robot's own kinematics and do not know or care
whether a camera or a checkerboard is mounted on the resulting frame.
"""

import numpy as np
import rospy
import tf2_ros
import geometry_msgs.msg

from extrinsic_calibration_eyeInHand.config import Config
from extrinsic_calibration_eyeInHand.pose_topic_io import (
    resolve_message_class, extract_pose, UnsupportedPoseMessageError)
from extrinsic_calibration_eyeInHand.transforms import (
    quaternion_normalize, compose, relative_transform_error)


class PoseToTfAdapter(object):
    def __init__(self, config, topic, parent_frame, child_frame):
        self.config = config
        self.topic = topic
        self.parent_frame = parent_frame
        self.child_frame = child_frame

        pa = config['pose_adapter']
        self.unit_scale = 0.001 if pa['position_unit'] == 'mm' else 1.0
        self.max_pose_age_s = pa['max_pose_age_s']
        self.min_quat_norm = pa['min_quaternion_norm']
        self.discontinuity_translation_m = pa['discontinuity_translation_m']
        self.discontinuity_rotation_deg = pa['discontinuity_rotation_deg']
        self.min_publish_rate_hz = pa['min_publish_rate_hz']

        self.broadcaster = tf2_ros.TransformBroadcaster()

        self._last_transform = None
        self._last_msg_wall_time = None
        self._msg_count = 0
        self._invalid_count = 0
        self._rate_estimate = None

        msg_class, type_str = self._resolve_with_retry(topic, timeout_s=30.0)
        rospy.loginfo(
            "pose_to_tf_node: subscribing to '%s' (type=%s), unit=%s, "
            "publishing TF %s -> %s",
            topic, type_str, pa['position_unit'], parent_frame, child_frame)

        self._sub = rospy.Subscriber(topic, msg_class, self._callback, queue_size=10)
        rospy.Timer(rospy.Duration(1.0), self._watchdog)

    @staticmethod
    def _resolve_with_retry(topic, timeout_s):
        """The robot driver and this adapter are typically brought up by the
        same roslaunch file with no ordering guarantee; retry instead of
        crashing the whole launch tree on a startup race."""
        start = rospy.Time.now()
        warned = False
        while not rospy.is_shutdown():
            try:
                return resolve_message_class(topic)
            except UnsupportedPoseMessageError as exc:
                if not warned:
                    rospy.logwarn("pose_to_tf_node: %s (will keep retrying for %.0f s)", exc, timeout_s)
                    warned = True
                if (rospy.Time.now() - start).to_sec() > timeout_s:
                    raise
                rospy.sleep(0.5)
        raise UnsupportedPoseMessageError('Shutdown requested while waiting for %s' % topic)

    def _watchdog(self, _event):
        if self._last_msg_wall_time is None:
            rospy.logwarn_throttle(5.0, "pose_to_tf_node: no message yet received on '%s'" % self.topic)
            return
        age = (rospy.Time.now() - self._last_msg_wall_time).to_sec()
        if age > max(2.0, 3.0 / max(self.min_publish_rate_hz, 0.1)):
            rospy.logwarn_throttle(
                5.0, "pose_to_tf_node: no message on '%s' for %.2f s" % (self.topic, age))

    def _callback(self, msg):
        now = rospy.Time.now()
        if self._last_msg_wall_time is not None:
            dt = (now - self._last_msg_wall_time).to_sec()
            if dt > 1e-6:
                self._rate_estimate = 1.0 / dt
        self._last_msg_wall_time = now
        self._msg_count += 1

        try:
            position, orientation, stamp, _frame_id, kind = extract_pose(msg)
        except UnsupportedPoseMessageError as exc:
            rospy.logerr_throttle(5.0, "pose_to_tf_node: %s" % exc)
            return

        position = tuple(p * self.unit_scale for p in position)

        if not all(np.isfinite(v) for v in position):
            self._invalid_count += 1
            rospy.logwarn_throttle(5.0, "pose_to_tf_node: rejecting non-finite position %r" % (position,))
            return
        if not all(np.isfinite(v) for v in orientation):
            self._invalid_count += 1
            rospy.logwarn_throttle(5.0, "pose_to_tf_node: rejecting non-finite quaternion %r" % (orientation,))
            return

        norm = float(np.linalg.norm(orientation))
        if norm < self.min_quat_norm:
            self._invalid_count += 1
            rospy.logwarn_throttle(
                5.0, "pose_to_tf_node: rejecting near-zero-norm quaternion (norm=%.6f)" % norm)
            return
        orientation = tuple(quaternion_normalize(orientation).tolist())

        if stamp is None or stamp.to_sec() == 0.0:
            stamp = now
        else:
            age = (now - stamp).to_sec()
            if age > self.max_pose_age_s:
                rospy.logwarn_throttle(
                    5.0, "pose_to_tf_node: message stamp is %.3f s old (> %.3f s)" %
                    (age, self.max_pose_age_s))

        T = compose(position, orientation)
        if self._last_transform is not None:
            t_err, r_err = relative_transform_error(self._last_transform, T)
            if (t_err > self.discontinuity_translation_m
                    or r_err > self.discontinuity_rotation_deg):
                rospy.logwarn_throttle(
                    2.0,
                    "pose_to_tf_node: discontinuity vs previous pose "
                    "(translation=%.4f m, rotation=%.2f deg) on topic %r "
                    "kind=%s -- verify units/frame per section 6" %
                    (t_err, r_err, self.topic, kind))
        self._last_transform = T

        tf_msg = geometry_msgs.msg.TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.parent_frame
        tf_msg.child_frame_id = self.child_frame
        tf_msg.transform.translation.x = position[0]
        tf_msg.transform.translation.y = position[1]
        tf_msg.transform.translation.z = position[2]
        tf_msg.transform.rotation.x = orientation[0]
        tf_msg.transform.rotation.y = orientation[1]
        tf_msg.transform.rotation.z = orientation[2]
        tf_msg.transform.rotation.w = orientation[3]
        self.broadcaster.sendTransform(tf_msg)


def main():
    rospy.init_node('pose_to_tf_node')
    config = Config.load_for_node()

    moving_frame = rospy.get_param('~which', config['robot_moving_frame'])
    if moving_frame not in ('end_effector', 'tooltip'):
        rospy.logfatal("pose_to_tf_node: ~which must be 'end_effector' or 'tooltip', got %r", moving_frame)
        return

    frames = config['frames']
    if moving_frame == 'end_effector':
        default_topic = config['ros']['end_effector_pose_topic']
        default_child = frames['end_effector_frame']
    else:
        default_topic = config['ros']['tooltip_pose_topic']
        default_child = frames['tooltip_frame']

    topic = rospy.get_param('~pose_topic', default_topic)
    parent_frame = rospy.get_param('~parent_frame', frames['robot_base_frame'])
    child_frame = rospy.get_param('~child_frame', default_child)

    PoseToTfAdapter(config, topic, parent_frame, child_frame)
    rospy.spin()


if __name__ == '__main__':
    main()
