from __future__ import division, print_function

import copy
import os


DEFAULT_CONFIG = {
    'ros': {
        'color_image_topic': '/camera/color/image_raw',
        'color_info_topic': '/camera/color/camera_info',
    },
    'checkerboard': {
        # Number of INNER corners, not the number of black/white squares.
        'inner_corners_x': 9,
        'inner_corners_y': 6,
        'square_size_m': 0.030,
        'frame_id': 'checkerboard',
        'min_board_coverage_fraction': 0.05,
        'min_corner_margin_px': 10.0,
    },
    'acquisition': {
        'min_accepted_images': 30,
        'max_accepted_images': 40,
        'min_translation_diff_m': 0.05,
        'min_rotation_diff_deg': 8.0,
    },
    'image_quality': {
        'blur_laplacian_var_min': 60.0,
        'underexposed_mean_max': 40.0,
        'overexposed_mean_min': 215.0,
        'saturated_pixel_fraction_max': 0.05,
        # A frame whose per-image RMSE exceeds this is almost certainly a
        # correspondence/ordering error or an extreme-angle instability
        # rather than a genuine intrinsics problem, so it is rejected
        # before it can pollute the dataset (section 11).
        'max_sane_rmse_px': 50.0,
    },
    'coverage_grid': {
        'cols': 5,
        'rows': 4,
    },
    'distance_buckets_m': [0.3, 0.6, 0.9],
    'tilt_buckets_deg': [15.0, 35.0],
    'board_size_buckets_fraction': [0.10, 0.25],
    'acceptance_criteria': {
        'pass_rmse_px': 0.8,
        'pass_p95_px': 1.5,
        'pass_per_image_rmse_px': 1.0,
        'warn_rmse_px': 1.2,
        'fail_rmse_px': 1.2,
        'fail_per_image_rmse_px': 1.5,
    },
    'independent_calibration': {
        'enabled': True,
        'train_fraction': 0.75,
        'holdout_improvement_small_pct': 10.0,
        'holdout_improvement_significant_pct': 25.0,
        'min_images_required': 8,
    },
    'output': {
        'base_directory': '~/intrinsic_validation_sessions',
    },
}


def _deep_update(base, override):
    for key, value in override.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            _deep_update(base[key], value)
        else:
            base[key] = value
    return base


class Config(object):
    """Holds every parameter used by the validation pipeline.

    Per section 4/5 of the specification, checkerboard geometry, topic
    names, quality thresholds and acceptance criteria must be configurable
    rather than hard-coded in the detector/evaluator modules. Every module
    in this package receives its parameters from a Config instance instead
    of embedding constants.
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

        acq = self._data['acquisition']
        if acq['min_accepted_images'] > acq['max_accepted_images']:
            raise ValueError('min_accepted_images must be <= max_accepted_images')

        grid = self._data['coverage_grid']
        if grid['cols'] < 1 or grid['rows'] < 1:
            raise ValueError('coverage_grid rows/cols must be >= 1')

        ic = self._data['independent_calibration']
        if not (0.0 < ic['train_fraction'] < 1.0):
            raise ValueError('independent_calibration.train_fraction must be in (0, 1)')

    def __getitem__(self, key):
        return self._data[key]

    def get(self, key, default=None):
        return self._data.get(key, default)

    def as_dict(self):
        return copy.deepcopy(self._data)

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
        # rospy hands back plain dicts already; guard against non-dict params.
        if not isinstance(overrides, dict):
            overrides = {}
        return cls(overrides)
