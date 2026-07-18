#!/usr/bin/env python2
from __future__ import division, print_function

"""Section 31: publishes the saved calibration as a single static TF edge,
robot hand frame -> D455 color optical frame (H -> C).

Unlike the eye-to-hand package's publisher, this does NOT publish anything
between the robot base frame and the camera -- that edge (B -> C) is not
static here, because the camera moves with the robot. This node only
publishes the truly-fixed H -> C edge; the (dynamic) B -> H edge must
already be published elsewhere in normal operation (the robot driver /
robot_state_publisher, NOT this package -- see extrinsic_val_eyeInHand.txt
section 31). TF then composes B -> H -> C into a live B -> C automatically.

Usage:
    rosrun extrinsic_calibration_eyeInHand static_calibration_publisher_node.py \
        _calibration_file:=/path/to/extrinsic_calibration_eye_in_hand_result.yaml

Do not also run easy_handeye's own publish.launch (or any other node)
publishing a transform on the same H -> C edge -- TF does not allow a
frame to have two parents.
"""

import rospy
import tf2_ros
import geometry_msgs.msg

from extrinsic_calibration_eyeInHand import utils


def main():
    rospy.init_node('static_calibration_publisher_node')
    calibration_file = rospy.get_param('~calibration_file')

    calib = utils.load_yaml(calibration_file)
    h_t_c = calib['H_T_C']
    hand_frame = rospy.get_param('~hand_frame', h_t_c['parent_frame'])
    color_optical_frame = rospy.get_param('~color_optical_frame', h_t_c['child_frame'])

    translation = h_t_c['translation_xyz_m']
    quaternion = h_t_c['quaternion_xyzw']

    rospy.loginfo(
        'static_calibration_publisher_node: publishing H_T_C from %s: %s -> %s '
        '(this is a hand-frame-relative edge; the robot driver must separately '
        'publish base -> hand for a full base -> camera chain to exist)',
        calibration_file, hand_frame, color_optical_frame)

    broadcaster = tf2_ros.StaticTransformBroadcaster()
    msg = geometry_msgs.msg.TransformStamped()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = hand_frame
    msg.child_frame_id = color_optical_frame
    msg.transform.translation.x = translation[0]
    msg.transform.translation.y = translation[1]
    msg.transform.translation.z = translation[2]
    msg.transform.rotation.x = quaternion[0]
    msg.transform.rotation.y = quaternion[1]
    msg.transform.rotation.z = quaternion[2]
    msg.transform.rotation.w = quaternion[3]
    broadcaster.sendTransform(msg)

    rospy.spin()


if __name__ == '__main__':
    main()
