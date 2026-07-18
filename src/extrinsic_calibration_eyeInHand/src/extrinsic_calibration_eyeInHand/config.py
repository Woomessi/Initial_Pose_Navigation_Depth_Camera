from __future__ import division, print_function

import copy
import os


DEFAULT_CONFIG = {
    'ros': {
        'color_image_topic': '/camera/color/image_raw',
        'color_info_topic': '/camera/color/camera_info',
        'end_effector_pose_topic': '/cartesian_position/pose/end_effector',
        'tooltip_pose_topic': '/cartesian_position/pose/tooltip',
    },
    # The color optical frame id (C) is never hard-coded: it is read from the
    # CameraInfo header at runtime (section 10). Only the frames this project
    # itself defines are configured here.
    'frames': {
        'robot_base_frame': 'base_link',
        'end_effector_frame': 'calib_end_effector',
        'tooltip_frame': 'calib_tooltip',
        # The checkerboard is now rigidly mounted on a FIXED external stand
        # (section 9), not on the robot -- but it is still published under
        # this same TF frame name; only the physical object that carries it
        # has changed.
        'checkerboard_frame': 'checkerboard',
    },
    # Which robot topic/frame the D455 is rigidly mounted to for THIS
    # calibration run -- i.e. which frame becomes H ("hand") in H_T_C. Must
    # be one of 'end_effector' / 'tooltip' (section 5). Never mix the two in
    # one dataset.
    'robot_moving_frame': 'end_effector',
    'checkerboard': {
        # Inner corner counts, not the number of printed squares.
        'inner_corners_x': 12,
        'inner_corners_y': 9,
        'square_size_m': 0.013,
        'min_board_coverage_fraction': 0.05,
        'min_corner_margin_px': 10.0,
    },
    'image_quality': {
        'blur_laplacian_var_min': 60.0,
        'underexposed_mean_max': 40.0,
        'overexposed_mean_min': 215.0,
        'saturated_pixel_fraction_max': 0.05,
    },
    'reprojection': {
        'preferred_rmse_px': 0.5,
        'usable_rmse_px': 0.8,
        'reject_rmse_px': 1.0,
    },
    'pose_adapter': {
        # Incoming position unit on the raw robot topics; converted to
        # metres before publication. One of 'm' / 'mm'.
        'position_unit': 'm',
        'max_pose_age_s': 0.5,
        'min_quaternion_norm': 0.5,
        'discontinuity_translation_m': 0.05,
        'discontinuity_rotation_deg': 15.0,
        'min_publish_rate_hz': 5.0,
    },
    'stability': {
        'window_size': 10,
        'robot_translation_thresh_m': 0.0005,
        'robot_rotation_thresh_deg': 0.1,
        'visual_translation_thresh_m': 0.001,
        'visual_rotation_thresh_deg': 0.2,
        'settle_time_s': 1.0,
    },
    'duplicate_rejection': {
        'translation_thresh_m': 0.015,
        'rotation_thresh_deg': 4.0,
    },
    'acquisition': {
        'min_samples': 25,
        'max_samples': 35,
    },
    'holdout': {
        'min_holdout_samples': 8,
    },
    'acceptance_criteria': {
        'pass_translation_mm': 3.0,
        'pass_rotation_deg': 0.5,
        'warn_translation_mm': 5.0,
        'warn_rotation_deg': 1.0,
        'pass_reprojection_rmse_px': 0.8,
    },
    'repeatability': {
        'translation_thresh_mm': 5.0,
        'rotation_thresh_deg': 1.0,
    },
    'output': {
        'base_directory': '~/extrinsic_calibration_eye_in_hand_sessions',
        'easy_handeye_namespace_prefix': 'easy_handeye',
    },
}

_VALID_MOVING_FRAMES = ('end_effector', 'tooltip')


def _deep_update(base, override):
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _deep_update(base[key], value)
        else:
            base[key] = value
    return base


class Config(object):
    """Holds every parameter used by the eye-in-hand extrinsic calibration
    pipeline.

    Nothing in the detector/adapter/validation modules is hard-coded; every
    module receives its parameters from a Config instance instead (mirrors
    the convention used by the eye-to-hand extrinsic_calibration package,
    and the intrinsic_validation package, in this workspace).
    """

    def __init__(self, overrides=None):
        data = copy.deepcopy(DEFAULT_CONFIG)
        if overrides:
            _deep_update(data, overrides)
        self._data = data
        self._validate()

    def _validate(self):
        cb = self._data['checkerboard']
        if cb['inner_corners_x'] < 2 or cb['inner_corners_y'] < 2:
            raise ValueError('Checkerboard inner corner counts must be >= 2')
        if cb['square_size_m'] <= 0:
            raise ValueError('square_size_m must be a positive value expressed in metres')
        if cb['square_size_m'] > 1.0:
            raise ValueError(
                'square_size_m looks too large (%.3f); it must be in metres, not mm' %
                cb['square_size_m'])

        if self._data['robot_moving_frame'] not in _VALID_MOVING_FRAMES:
            raise ValueError(
                "robot_moving_frame must be one of %s, got %r" %
                (_VALID_MOVING_FRAMES, self._data['robot_moving_frame']))

        acq = self._data['acquisition']
        if acq['min_samples'] > acq['max_samples']:
            raise ValueError('acquisition.min_samples must be <= acquisition.max_samples')

        unit = self._data['pose_adapter']['position_unit']
        if unit not in ('m', 'mm'):
            raise ValueError("pose_adapter.position_unit must be 'm' or 'mm', got %r" % unit)

    def __getitem__(self, key):
        return self._data[key]

    def get(self, key, default=None):
        return self._data.get(key, default)

    def as_dict(self):
        return copy.deepcopy(self._data)

    @property
    def robot_moving_frame_name(self):
        """The configured TF child frame name for the selected hand frame H
        (the frame the D455 is rigidly mounted to)."""
        if self._data['robot_moving_frame'] == 'end_effector':
            return self._data['frames']['end_effector_frame']
        return self._data['frames']['tooltip_frame']

    @property
    def robot_moving_pose_topic(self):
        if self._data['robot_moving_frame'] == 'end_effector':
            return self._data['ros']['end_effector_pose_topic']
        return self._data['ros']['tooltip_pose_topic']

    @property
    def output_base_directory(self):
        return os.path.expanduser(self._data['output']['base_directory'])

    @classmethod
    def from_yaml_file(cls, path):
        import yaml
        with open(path, 'r') as f:
            overrides = yaml.safe_load(f) or {}
        return cls(overrides)

    @classmethod
    def from_ros_params(cls, namespace='~'):
        """Reads overrides from the ROS parameter server so a launch file
        can override any default without editing this module."""
        import rospy
        overrides = rospy.get_param(namespace, {})
        if not isinstance(overrides, dict):
            overrides = {}
        return cls(overrides)

    @classmethod
    def load_for_node(cls):
        """Standard node bootstrap: prefer the ~config_file YAML path (set
        by every launch file in this package's config_file arg); fall back
        to inline ~config parameters for tests/rostest."""
        import os
        import rospy
        config_path = rospy.get_param('~config_file', '')
        if config_path:
            return cls.from_yaml_file(os.path.expanduser(config_path))
        return cls.from_ros_params('~config')
