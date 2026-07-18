#!/usr/bin/env python2
from __future__ import division, print_function

"""Section 6: interactive diagnostic for a single robot pose topic.

Run before writing any calibration logic. Prints the resolved message type,
units, frame semantics and update behaviour, and lets the operator perform
the controlled-movement checks from section 6 interactively:

    rosrun extrinsic_calibration_eyeInHand inspect_pose_topic.py /cartesian_position/pose/end_effector

Press ENTER to record a snapshot; move the robot between snapshots and
compare the printed deltas against the actual physical motion.
"""

import sys

import numpy as np
import rospy

from extrinsic_calibration_eyeInHand.pose_topic_io import resolve_message_class, extract_pose


class Inspector(object):
    def __init__(self, topic):
        self.topic = topic
        self.latest = None
        self.count = 0
        self.first_stamp_wall_gap = None
        msg_class, type_str = resolve_message_class(topic)
        print('Resolved message type: %s' % type_str)
        self.kind_printed = False
        self._sub = rospy.Subscriber(topic, msg_class, self._cb, queue_size=10)

    def _cb(self, msg):
        self.count += 1
        position, orientation, stamp, frame_id, kind = extract_pose(msg)
        if not self.kind_printed:
            print('Message shape recognized as: %s' % kind)
            print('Has header/timestamp: %s' % (stamp is not None))
            print('frame_id in header (if any): %r' % frame_id)
            self.kind_printed = True
        self.latest = {
            'position': position,
            'orientation': orientation,
            'stamp': stamp,
            'wall_time': rospy.Time.now(),
        }

    def snapshot(self):
        if self.latest is None:
            print('No message received yet.')
            return None
        p = self.latest['position']
        o = self.latest['orientation']
        norm = float(np.linalg.norm(o))
        print('position=(%.6f, %.6f, %.6f)  quaternion=(%.6f, %.6f, %.6f, %.6f) norm=%.6f' %
              (p[0], p[1], p[2], o[0], o[1], o[2], o[3], norm))
        print('quaternion order assumed (x, y, z, w); verify against your driver docs.')
        if abs(norm - 1.0) > 0.05:
            print('  WARNING: quaternion is not close to unit norm -- verify normalization.')
        return self.latest


def main():
    if len(sys.argv) < 2:
        print('Usage: rosrun extrinsic_calibration_eyeInHand inspect_pose_topic.py <topic>')
        sys.exit(1)
    topic = sys.argv[1]

    rospy.init_node('inspect_pose_topic', anonymous=True)
    inspector = Inspector(topic)

    print('')
    print('Waiting for messages on %s ...' % topic)
    rospy.sleep(1.0)

    print('')
    print('Section 6 checklist -- for each item, take a snapshot (ENTER), move the')
    print('robot a known way, then take another snapshot and compare:')
    print('  1. Move in the known positive base-X direction -> position X should increase.')
    print('  2. Rotate about one axis -> orientation should change consistently.')
    print('  3. Return to the start -> pose should return to (approximately) the first snapshot.')
    print('  4. Confirm the topic keeps publishing while the robot is stationary (rate below).')
    print('Press Ctrl-C to stop.')
    print('')

    last_count = 0
    try:
        while not rospy.is_shutdown():
            try:
                raw_input('Press ENTER to snapshot the current pose... ')
            except NameError:
                input('Press ENTER to snapshot the current pose... ')
            snap = inspector.snapshot()
            rate = inspector.count - last_count
            last_count = inspector.count
            print('(messages received since last snapshot: %d)' % rate)
            print('')
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
