#!/usr/bin/env python2
from __future__ import division, print_function

"""Sections 15, 16, 19: stop-and-sample acquisition.

Watches the robot TF (B -> selected hand frame H) and the checkerboard TF
(C -> G) published by pose_to_tf_node / checkerboard_detector_node. When
both have been stable for `stability.settle_time_s` and the current
checkerboard detection is accepted with acceptable reprojection error, it:

  1. Rejects the candidate if it duplicates an already-accepted robot pose
     (section 19).
  2. Calls easy_handeye's take_sample service, so the calibration backend's
     own sample list stays authoritative for compute_calibration/save.
  3. Records the full per-sample metadata (section 16) -- including the
     original and annotated images -- into its own session directory, kept
     in lock-step with easy_handeye's sample list so `remove_sample` /
     `clear_samples` stay consistent between the two.

Identical mechanism to the eye-to-hand package's recorder: "stable robot
pose + stable visual pose + accepted detection" gates a sample regardless
of which physical object (camera or checkerboard) is actually moving.

Services (all relative to this node's namespace):
  ~capture_sample   (std_srvs/Trigger) -- force a capture right now
  ~remove_sample    (easy_handeye_msgs/RemoveSample) -- remove by index
  ~clear_samples    (std_srvs/Trigger)
  ~save_session     (std_srvs/Trigger)
"""

import collections

import cv2
import numpy as np
import rospy
import tf2_ros
import yaml
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger, TriggerResponse

from easy_handeye_msgs.srv import TakeSample, RemoveSample, RemoveSampleResponse

from extrinsic_calibration_eyeInHand.config import Config
from extrinsic_calibration_eyeInHand.stability import StabilityBuffer
from extrinsic_calibration_eyeInHand.duplicate_check import DuplicateChecker
from extrinsic_calibration_eyeInHand.sample_io import SessionRecorder
from extrinsic_calibration_eyeInHand.transforms import compose


def _tf_to_matrix(transform):
    t = transform.translation
    q = transform.rotation
    return compose((t.x, t.y, t.z), (q.x, q.y, q.z, q.w))


class SampleRecorderNode(object):
    def __init__(self, config, namespace, robot_base_frame, hand_frame):
        self.config = config
        self.namespace = namespace.rstrip('/')
        self.robot_base_frame = robot_base_frame
        self.hand_frame = hand_frame
        self.robot_pose_topic = config.robot_moving_pose_topic
        self.checkerboard_frame = config['frames']['checkerboard_frame']
        self.color_optical_frame = None

        st = config['stability']
        self.robot_stability = StabilityBuffer(
            st['window_size'], st['robot_translation_thresh_m'], st['robot_rotation_thresh_deg'])
        self.visual_stability = StabilityBuffer(
            st['window_size'], st['visual_translation_thresh_m'], st['visual_rotation_thresh_deg'])
        self.settle_time_s = st['settle_time_s']
        self._stable_since = None

        self.duplicate_checker = DuplicateChecker(
            config['duplicate_rejection']['translation_thresh_m'],
            config['duplicate_rejection']['rotation_thresh_deg'])

        self.min_samples = config['acquisition']['min_samples']
        self.max_samples = config['acquisition']['max_samples']

        self.recorder = SessionRecorder(config.output_base_directory, session_kind='calibration')
        rospy.loginfo('sample_recorder_node: session directory = %s', self.recorder.session_dir)

        self._latest_status = None
        self._image_buffer = collections.OrderedDict()
        self._annotated_buffer = collections.OrderedDict()
        self._bridge = CvBridge()

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)

        rospy.Subscriber(config['ros']['color_info_topic'], CameraInfo, self._info_cb, queue_size=1)
        rospy.Subscriber(config['ros']['color_image_topic'], Image, self._image_cb, queue_size=2)
        rospy.Subscriber('/checkerboard_detector_node/annotated_image', Image,
                         self._annotated_cb, queue_size=2)
        rospy.Subscriber('/checkerboard_detector_node/status', String, self._status_cb, queue_size=5)

        rospy.Service('~capture_sample', Trigger, self._srv_capture)
        rospy.Service('~clear_samples', Trigger, self._srv_clear)
        rospy.Service('~save_session', Trigger, self._srv_save)
        rospy.Service('~remove_sample', RemoveSample, self._srv_remove)

        self._take_sample_srv = rospy.ServiceProxy(self.namespace + '/take_sample', TakeSample)
        self._remove_sample_srv = rospy.ServiceProxy(self.namespace + '/remove_sample', RemoveSample)

        rospy.Timer(rospy.Duration(0.1), self._tick)

    def _info_cb(self, msg):
        if self.color_optical_frame is None:
            self.color_optical_frame = msg.header.frame_id

    def _image_cb(self, msg):
        key = msg.header.stamp.to_sec()
        try:
            self._image_buffer[key] = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError:
            return
        while len(self._image_buffer) > 60:
            self._image_buffer.popitem(last=False)

    def _annotated_cb(self, msg):
        key = msg.header.stamp.to_sec()
        try:
            self._annotated_buffer[key] = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError:
            return
        while len(self._annotated_buffer) > 60:
            self._annotated_buffer.popitem(last=False)

    def _status_cb(self, msg):
        self._latest_status = yaml.safe_load(msg.data)

    def _tick(self, _event):
        now = rospy.Time(0)
        try:
            robot_tf = self.tf_buffer.lookup_transform(self.robot_base_frame, self.hand_frame, now)
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
            self.robot_stability.clear()
            self._stable_since = None
            return

        self.robot_stability.push(_tf_to_matrix(robot_tf.transform), robot_tf.header.stamp)

        if self.color_optical_frame is not None:
            try:
                board_tf = self.tf_buffer.lookup_transform(
                    self.color_optical_frame, self.checkerboard_frame, now)
                self.visual_stability.push(_tf_to_matrix(board_tf.transform), board_tf.header.stamp)
            except (tf2_ros.LookupException, tf2_ros.ExtrapolationException, tf2_ros.ConnectivityException):
                self.visual_stability.clear()

        robot_eval = self.robot_stability.evaluate()
        visual_eval = self.visual_stability.evaluate()
        detection_ok = bool(self._latest_status and self._latest_status.get('accepted')
                            and self._latest_status.get('reprojection_tier') in ('preferred', 'usable'))

        ready = robot_eval['stable'] and visual_eval['stable'] and detection_ok

        if ready:
            if self._stable_since is None:
                self._stable_since = rospy.Time.now()
            elif (rospy.Time.now() - self._stable_since).to_sec() >= self.settle_time_s:
                self._attempt_auto_capture(robot_eval, visual_eval)
        else:
            self._stable_since = None

    def _attempt_auto_capture(self, robot_eval, visual_eval):
        if len(self.recorder.active_samples()) >= self.max_samples:
            rospy.logwarn_throttle(10.0, 'sample_recorder_node: max_samples (%d) reached' % self.max_samples)
            return
        candidate_robot_T = robot_eval['reference_transform']
        is_dup, closest_t, closest_r = self.duplicate_checker.check(candidate_robot_T)
        if is_dup:
            rospy.loginfo_throttle(
                5.0, 'sample_recorder_node: skipping duplicate-ish pose '
                '(closest existing sample: %.4f m, %.3f deg)' % (closest_t, closest_r))
            return
        self._capture(robot_eval, visual_eval)
        self._stable_since = None

    def _capture(self, robot_eval, visual_eval):
        try:
            resp = self._take_sample_srv()
        except rospy.ServiceException as exc:
            rospy.logerr('sample_recorder_node: take_sample service call failed: %s', exc)
            return

        sample = self.recorder.new_sample()
        sample.image_stamp = self._latest_status.get('stamp') if self._latest_status else None
        sample.robot_stamp = rospy.Time.now().to_sec()
        sample.robot_pose_topic = self.robot_pose_topic
        sample.robot_moving_frame = self.hand_frame
        sample.robot_transform = robot_eval['reference_transform']
        sample.checkerboard_transform = visual_eval['reference_transform']
        sample.reprojection_stats = self._latest_status.get('reprojection') if self._latest_status else None
        sample.image_centre_px = self._latest_status.get('centre_px') if self._latest_status else None
        sample.image_coverage_fraction = self._latest_status.get('coverage_fraction') if self._latest_status else None
        sample.checkerboard_distance_m = self._latest_status.get('distance_m') if self._latest_status else None
        sample.checkerboard_tilt_deg = self._latest_status.get('tilt_deg') if self._latest_status else None
        sample.robot_stability = {
            'max_translation_error_m': robot_eval['max_translation_error_m'],
            'max_rotation_error_deg': robot_eval['max_rotation_error_deg'],
        }
        sample.visual_stability = {
            'max_translation_error_m': visual_eval['max_translation_error_m'],
            'max_rotation_error_deg': visual_eval['max_rotation_error_deg'],
        }
        sample.accepted = True

        original_image = self._closest_buffered(self._image_buffer, sample.image_stamp)
        annotated_image = self._closest_buffered(self._annotated_buffer, sample.image_stamp)
        self.recorder.add(sample, original_image=original_image, annotated_image=annotated_image)
        self.duplicate_checker.add(sample.robot_transform)

        n_active = len(self.recorder.active_samples())
        rospy.loginfo(
            'sample_recorder_node: captured sample #%d (%d/%d..%d, easy_handeye sample count=%d)',
            sample.index, n_active, self.min_samples, self.max_samples,
            len(resp.samples.hand_world_samples))
        self.recorder.save()

    @staticmethod
    def _closest_buffered(buffer_dict, target_stamp):
        if not buffer_dict or target_stamp is None:
            return None
        keys = np.array(list(buffer_dict.keys()))
        idx = int(np.argmin(np.abs(keys - target_stamp)))
        return buffer_dict[keys[idx]]

    def _srv_capture(self, _req):
        robot_eval = self.robot_stability.evaluate()
        visual_eval = self.visual_stability.evaluate()
        if not (robot_eval['stable'] and visual_eval['stable']):
            return TriggerResponse(success=False, message='Robot/visual pose not currently stable.')
        self._capture(robot_eval, visual_eval)
        return TriggerResponse(success=True, message='Captured sample #%d' % (len(self.recorder.samples) - 1))

    def _srv_clear(self, _req):
        try:
            while True:
                resp = self._remove_sample_srv(sample_index=0)
                if not resp.samples.hand_world_samples:
                    break
        except rospy.ServiceException:
            pass
        for s in self.recorder.samples:
            s.active = False
            s.removal_reason = 'clear_all'
        self.recorder.save()
        return TriggerResponse(success=True, message='Cleared all samples.')

    def _srv_remove(self, req):
        try:
            resp = self._remove_sample_srv(sample_index=req.sample_index)
        except rospy.ServiceException as exc:
            rospy.logerr('remove_sample failed: %s', exc)
            return RemoveSampleResponse()
        self.recorder.remove(req.sample_index, reason='operator_removed')
        self.recorder.save()
        return resp

    def _srv_save(self, _req):
        path = self.recorder.save()
        return TriggerResponse(success=True, message='Saved to %s' % path)


def main():
    rospy.init_node('sample_recorder_node')
    config = Config.load_for_node()
    namespace = rospy.get_param(
        '~easy_handeye_namespace',
        # easy_handeye's own calibrate.launch always appends '_eye_on_hand'
        # (never '_eye_in_hand') to namespace_prefix when eye_on_hand:=true --
        # match it exactly or take_sample/compute_calibration will silently
        # target the wrong (nonexistent) namespace.
        '/%s_eye_on_hand' % config['output']['easy_handeye_namespace_prefix'])
    robot_base_frame = config['frames']['robot_base_frame']
    hand_frame = config.robot_moving_frame_name
    SampleRecorderNode(config, namespace, robot_base_frame, hand_frame)
    rospy.spin()


if __name__ == '__main__':
    main()
