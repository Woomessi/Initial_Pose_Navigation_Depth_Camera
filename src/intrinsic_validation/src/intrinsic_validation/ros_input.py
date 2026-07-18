from __future__ import division, print_function

import threading

import numpy as np
import rospy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import CameraInfo, Image


class ImageSnapshot(object):
    """A single color-image observation together with its header."""

    def __init__(self, cv_image, header, encoding):
        self.image = cv_image
        self.header = header
        self.encoding = encoding
        self.width = cv_image.shape[1]
        self.height = cv_image.shape[0]


class RosInputHandler(object):
    """The ROS input component (section 23).

    Responsible only for receiving `/camera/color/image_raw` and
    `/camera/color/camera_info`, converting the ROS image into an
    OpenCV-compatible array, and checking that the two streams are
    consistent. This class never publishes anything and never touches the
    RealSense driver's dynamic reconfiguration -- it is a passive reader of
    already-published topics, per section 2's "must only read" requirement.
    """

    def __init__(self, image_topic, info_topic):
        self.image_topic = image_topic
        self.info_topic = info_topic
        self._bridge = CvBridge()
        self._lock = threading.Lock()

        self._latest_snapshot = None
        self._latest_camera_info = None
        self._first_camera_info = None

        self._image_sub = rospy.Subscriber(image_topic, Image, self._image_cb, queue_size=1)
        self._info_sub = rospy.Subscriber(info_topic, CameraInfo, self._info_cb, queue_size=1)

    def _image_cb(self, msg):
        try:
            cv_image = self._bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as exc:
            rospy.logwarn_throttle(5.0, 'cv_bridge conversion failed: %s' % exc)
            return
        snapshot = ImageSnapshot(cv_image, msg.header, msg.encoding)
        with self._lock:
            self._latest_snapshot = snapshot

    def _info_cb(self, msg):
        with self._lock:
            self._latest_camera_info = msg
            if self._first_camera_info is None:
                self._first_camera_info = msg

    def get_latest(self):
        """Returns (ImageSnapshot, CameraInfo) or (None, None) if not ready."""
        with self._lock:
            if self._latest_snapshot is None or self._latest_camera_info is None:
                return None, None
            return self._latest_snapshot, self._latest_camera_info

    def get_first_camera_info(self):
        """The first CameraInfo received; this is what section 5 requires be
        saved and used as the frozen 'factory' model for the whole session."""
        with self._lock:
            return self._first_camera_info

    def wait_for_data(self, timeout=15.0):
        rate = rospy.Rate(20)
        start = rospy.Time.now()
        while not rospy.is_shutdown():
            with self._lock:
                ready = self._latest_snapshot is not None and self._latest_camera_info is not None
            if ready:
                return True
            if (rospy.Time.now() - start).to_sec() > timeout:
                return False
            rate.sleep()
        return False


def check_frame_consistency(snapshot, camera_info):
    """Mandatory consistency checks from section 5. Returns a list of
    human-readable issue strings; empty list means everything checked out."""
    issues = []

    if snapshot.width != camera_info.width or snapshot.height != camera_info.height:
        issues.append(
            'Image size (%dx%d) does not match CameraInfo (%dx%d)' %
            (snapshot.width, snapshot.height, camera_info.width, camera_info.height))

    K = np.asarray(camera_info.K, dtype=np.float64).reshape(3, 3)
    fx, fy = K[0, 0], K[1, 1]
    cx, cy = K[0, 2], K[1, 2]
    if not (np.isfinite(fx) and np.isfinite(fy)) or fx <= 0 or fy <= 0:
        issues.append('Non-positive or invalid focal length in K: fx=%r fy=%r' % (fx, fy))

    if not (0.0 <= cx <= camera_info.width and 0.0 <= cy <= camera_info.height):
        issues.append(
            'Principal point (%.1f, %.1f) lies outside the %dx%d image' %
            (cx, cy, camera_info.width, camera_info.height))

    D = np.asarray(camera_info.D, dtype=np.float64)
    if D.size == 0:
        issues.append('Distortion coefficient vector D is empty')
    elif D.size not in (4, 5, 8, 12, 14):
        issues.append('Distortion coefficient vector D has an unusual size (%d)' % D.size)

    if snapshot.header.frame_id and camera_info.header.frame_id:
        if snapshot.header.frame_id != camera_info.header.frame_id:
            issues.append(
                'Image frame_id (%s) differs from CameraInfo frame_id (%s)' %
                (snapshot.header.frame_id, camera_info.header.frame_id))

    return issues


def camera_info_to_dict(camera_info):
    """Full CameraInfo content, preserved verbatim (section 5's requirement
    to keep K, D, R, P and not just the focal lengths)."""
    return {
        'header': {
            'frame_id': camera_info.header.frame_id,
            'stamp_sec': camera_info.header.stamp.to_sec() if camera_info.header.stamp else None,
        },
        'width': camera_info.width,
        'height': camera_info.height,
        'distortion_model': camera_info.distortion_model,
        'D': list(camera_info.D),
        'K': list(camera_info.K),
        'R': list(camera_info.R),
        'P': list(camera_info.P),
        'binning_x': camera_info.binning_x,
        'binning_y': camera_info.binning_y,
        'roi': {
            'x_offset': camera_info.roi.x_offset,
            'y_offset': camera_info.roi.y_offset,
            'height': camera_info.roi.height,
            'width': camera_info.roi.width,
            'do_rectify': camera_info.roi.do_rectify,
        },
    }


def camera_matrix_from_info(camera_info):
    return np.asarray(camera_info.K, dtype=np.float64).reshape(3, 3)


def dist_coeffs_from_info(camera_info):
    return np.asarray(camera_info.D, dtype=np.float64).reshape(-1, 1)
