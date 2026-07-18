#!/usr/bin/env python2
from __future__ import division, print_function

"""Section 31: publishes the saved calibration as a single static TF edge,
robot_base_frame -> D455 color optical frame (B -> C).

Usage:
    rosrun extrinsic_calibration static_calibration_publisher_node.py \
        _calibration_file:=/path/to/extrinsic_calibration_result.yaml

Do not also run easy_handeye's own publish.launch (or any other node)
publishing a transform between the same two frames -- TF does not allow a
frame to have two parents, and running both would fight over the same edge.
"""

import rospy
import tf2_ros
import geometry_msgs.msg

from extrinsic_calibration import utils


def main():
    rospy.init_node('static_calibration_publisher_node')
    calibration_file = rospy.get_param('~calibration_file')

    calib = utils.load_yaml(calibration_file)
    b_t_c = calib['B_T_C']
    parent_frame = rospy.get_param('~robot_base_frame', b_t_c['parent_frame'])
    child_frame = rospy.get_param('~color_optical_frame', b_t_c['child_frame'])

    translation = b_t_c['translation_xyz_m']
    quaternion = b_t_c['quaternion_xyzw']

    rospy.loginfo(
        'static_calibration_publisher_node: publishing B_T_C from %s: %s -> %s',
        calibration_file, parent_frame, child_frame)

    broadcaster = tf2_ros.StaticTransformBroadcaster()
    msg = geometry_msgs.msg.TransformStamped()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = parent_frame
    msg.child_frame_id = child_frame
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
