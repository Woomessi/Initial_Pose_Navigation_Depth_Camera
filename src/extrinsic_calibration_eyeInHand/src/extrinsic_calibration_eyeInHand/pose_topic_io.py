from __future__ import division, print_function

"""Generic handling of the robot pose topics (section 6/7).

The topic names in extrinsic_val_eyeInHand.txt do not guarantee a
particular message type or transformation direction/convention. This
module resolves the published message type at runtime and extracts
(position, orientation, stamp, frame_id) from any of the common pose-like
message shapes, so the same pose_to_tf_node.py works regardless of which
one the robot driver actually publishes. Identical to the eye-to-hand
package -- the robot pose topics do not know or care what is mounted on
the resulting frame.
"""

import rospy

from extrinsic_calibration_eyeInHand.transforms import quaternion_from_rpy


class UnsupportedPoseMessageError(Exception):
    pass


def resolve_message_class(topic):
    """Looks up the concrete message class currently publishing on `topic`
    via the ROS master, without requiring the caller to know the type in
    advance (section 6.1: "inspect the ROS message type of both pose
    topics")."""
    import roslib.message
    resolved = rospy.resolve_name(topic)
    published = rospy.get_published_topics()
    type_str = None
    for name, type_name in published:
        if name == resolved:
            type_str = type_name
            break
    if type_str is None:
        raise UnsupportedPoseMessageError(
            'Topic %s is not currently published; cannot resolve its message type. '
            'Start the robot driver first, or set ros/<...>_message_type explicitly.'
            % topic)
    msg_class = roslib.message.get_message_class(type_str)
    if msg_class is None:
        raise UnsupportedPoseMessageError(
            'Could not load message class for type %s (topic %s)' % (type_str, topic))
    return msg_class, type_str


def extract_pose(msg):
    """Extracts (position, orientation, stamp, frame_id, kind) from any of
    the pose-like message shapes listed in section 6:

      * geometry_msgs/PoseStamped   (stamped, has frame_id)
      * geometry_msgs/Pose          (unstamped)
      * geometry_msgs/TransformStamped
      * geometry_msgs/Transform
      * geometry_msgs/PoseWithCovarianceStamped
      * lwr_controllers/PoseRPY (position: Vector3; orientation: RPY in
        radians, KDL fixed-axis convention -- converted to quaternion here)

    `position` is (x, y, z) in the message's native units (NOT yet
    converted to metres); `orientation` is (x, y, z, w). It is normalized
    already for the PoseRPY conversion, but NOT yet normalized for the
    quaternion-native shapes below (callers must still normalize).
    `stamp` is a rospy.Time or None if the message carries no header.
    """
    if hasattr(msg, 'pose') and hasattr(msg.pose, 'pose'):
        # PoseWithCovarianceStamped
        p = msg.pose.pose.position
        o = msg.pose.pose.orientation
        stamp = msg.header.stamp
        frame_id = msg.header.frame_id
        kind = 'PoseWithCovarianceStamped'
    elif hasattr(msg, 'pose') and hasattr(msg, 'header'):
        # PoseStamped
        p = msg.pose.position
        o = msg.pose.orientation
        stamp = msg.header.stamp
        frame_id = msg.header.frame_id
        kind = 'PoseStamped'
    elif (hasattr(msg, 'position') and hasattr(msg, 'orientation')
          and hasattr(msg.orientation, 'roll') and hasattr(msg.orientation, 'pitch')
          and hasattr(msg.orientation, 'yaw')):
        # lwr_controllers/PoseRPY -- must be checked before the generic
        # Pose branch below, since it also has .position/.orientation but
        # .orientation is roll/pitch/yaw, not a quaternion.
        p = msg.position
        position = (float(p.x), float(p.y), float(p.z))
        orientation = quaternion_from_rpy(
            float(msg.orientation.roll), float(msg.orientation.pitch), float(msg.orientation.yaw))
        return position, tuple(orientation), None, None, 'PoseRPY'
    elif hasattr(msg, 'position') and hasattr(msg, 'orientation'):
        # Pose (unstamped)
        p = msg.position
        o = msg.orientation
        stamp = None
        frame_id = None
        kind = 'Pose'
    elif hasattr(msg, 'transform') and hasattr(msg, 'header'):
        # TransformStamped
        p = msg.transform.translation
        o = msg.transform.rotation
        stamp = msg.header.stamp
        frame_id = msg.header.frame_id
        kind = 'TransformStamped'
    elif hasattr(msg, 'translation') and hasattr(msg, 'rotation'):
        # Transform (unstamped)
        p = msg.translation
        o = msg.rotation
        stamp = None
        frame_id = None
        kind = 'Transform'
    else:
        raise UnsupportedPoseMessageError(
            'Message type %s does not look like a Pose/PoseStamped/Transform/'
            'TransformStamped/PoseWithCovarianceStamped. Extend '
            'extrinsic_calibration_eyeInHand.pose_topic_io.extract_pose to '
            'support it after verifying its field semantics per section 6.'
            % type(msg).__name__)

    position = (float(p.x), float(p.y), float(p.z))
    orientation = (float(o.x), float(o.y), float(o.z), float(o.w))
    return position, orientation, stamp, frame_id, kind
