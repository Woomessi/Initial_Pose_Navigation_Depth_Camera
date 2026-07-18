#!/usr/bin/env python2
from __future__ import division, print_function

"""Section 5: verify that E_T_T = inv(B_T_E) * B_T_T stays constant while
the robot moves, before committing to either the end-effector or tooltip
topic as the frame the D455 is rigidly mounted to.

Usage:
    rosrun extrinsic_calibration_eyeInHand check_ee_tooltip_consistency.py

Move the robot to a new pose, press ENTER to record a sample, repeat for
several (>= 5) diverse poses, then Ctrl-C to see the summary.

Identical to the eye-to-hand package's tool: this check is about the
robot's own kinematics and does not depend on which hand-eye configuration
is being calibrated.
"""

import numpy as np
import rospy

from extrinsic_calibration_eyeInHand.config import Config
from extrinsic_calibration_eyeInHand.pose_topic_io import resolve_message_class, extract_pose
from extrinsic_calibration_eyeInHand.transforms import compose, invert, mean_transform, relative_transform_error


class DualPoseRecorder(object):
    def __init__(self, ee_topic, tooltip_topic, unit_scale):
        self.unit_scale = unit_scale
        self.latest_ee = None
        self.latest_tooltip = None

        ee_class, ee_type = resolve_message_class(ee_topic)
        tt_class, tt_type = resolve_message_class(tooltip_topic)
        rospy.loginfo('end_effector topic %s resolved as %s', ee_topic, ee_type)
        rospy.loginfo('tooltip topic %s resolved as %s', tooltip_topic, tt_type)

        rospy.Subscriber(ee_topic, ee_class, self._ee_cb, queue_size=10)
        rospy.Subscriber(tooltip_topic, tt_class, self._tooltip_cb, queue_size=10)

    def _ee_cb(self, msg):
        position, orientation, _stamp, _frame_id, _kind = extract_pose(msg)
        position = tuple(p * self.unit_scale for p in position)
        self.latest_ee = compose(position, orientation)

    def _tooltip_cb(self, msg):
        position, orientation, _stamp, _frame_id, _kind = extract_pose(msg)
        position = tuple(p * self.unit_scale for p in position)
        self.latest_tooltip = compose(position, orientation)

    def ready(self):
        return self.latest_ee is not None and self.latest_tooltip is not None


def main():
    rospy.init_node('check_ee_tooltip_consistency', anonymous=True)
    config = Config.load_for_node()

    unit_scale = 0.001 if config['pose_adapter']['position_unit'] == 'mm' else 1.0
    ee_topic = rospy.get_param('~end_effector_pose_topic', config['ros']['end_effector_pose_topic'])
    tooltip_topic = rospy.get_param('~tooltip_pose_topic', config['ros']['tooltip_pose_topic'])

    recorder = DualPoseRecorder(ee_topic, tooltip_topic, unit_scale)
    rospy.sleep(1.0)

    print('')
    print('Move the robot to a new pose, then press ENTER to record E_T_T for that pose.')
    print('Collect several (>= 5) geometrically diverse poses, then Ctrl-C for the summary.')
    print('')

    e_t_t_samples = []
    try:
        while not rospy.is_shutdown():
            try:
                raw_input('ENTER to record sample #%d... ' % (len(e_t_t_samples) + 1))
            except NameError:
                input('ENTER to record sample #%d... ' % (len(e_t_t_samples) + 1))
            if not recorder.ready():
                print('  Still waiting for both topics to publish at least one message.')
                continue
            b_t_e = recorder.latest_ee
            b_t_t = recorder.latest_tooltip
            e_t_t = invert(b_t_e).dot(b_t_t)
            e_t_t_samples.append(e_t_t)
            t, q = e_t_t[:3, 3], e_t_t
            print('  E_T_T translation: (%.5f, %.5f, %.5f) m' % (t[0], t[1], t[2]))
    except KeyboardInterrupt:
        pass

    print('')
    if len(e_t_t_samples) < 2:
        print('Need at least 2 samples to evaluate consistency; collected %d.' % len(e_t_t_samples))
        return

    T_mean = mean_transform(e_t_t_samples)
    max_t_err = 0.0
    max_r_err = 0.0
    print('Per-sample deviation from the mean E_T_T:')
    for i, T in enumerate(e_t_t_samples):
        t_err, r_err = relative_transform_error(T_mean, T)
        max_t_err = max(max_t_err, t_err)
        max_r_err = max(max_r_err, r_err)
        print('  sample %2d: translation error=%.5f m  rotation error=%.4f deg' % (i, t_err, r_err))

    print('')
    print('Max translation deviation: %.5f m' % max_t_err)
    print('Max rotation deviation: %.4f deg' % max_r_err)
    if max_t_err < 0.002 and max_r_err < 0.5:
        print('E_T_T looks constant: either frame may be used as the calibration hand frame.')
    else:
        print('WARNING: E_T_T is NOT constant within a tight tolerance. Investigate before '
              'calibrating -- do not assume the end-effector/tooltip topics are consistent.')


if __name__ == '__main__':
    main()
