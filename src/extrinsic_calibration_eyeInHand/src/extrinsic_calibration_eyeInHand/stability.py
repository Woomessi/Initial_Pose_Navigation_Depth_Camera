from __future__ import division, print_function

import collections

from extrinsic_calibration_eyeInHand.transforms import mean_transform, relative_transform_error


class StabilityBuffer(object):
    """Section 15: evaluates pose stability over several consecutive
    measurements rather than a single message. Generic over any 4x4
    transform stream -- used for both the robot pose and the visual
    (checkerboard) pose.
    """

    def __init__(self, window_size, translation_thresh_m, rotation_thresh_deg):
        self.window_size = window_size
        self.translation_thresh_m = translation_thresh_m
        self.rotation_thresh_deg = rotation_thresh_deg
        self._buffer = collections.deque(maxlen=window_size)

    def push(self, T, stamp=None):
        self._buffer.append((stamp, T))

    def clear(self):
        self._buffer.clear()

    def is_full(self):
        return len(self._buffer) == self.window_size

    def evaluate(self):
        """Returns a dict with 'stable' (bool), 'max_translation_error_m',
        'max_rotation_error_deg', 'reference_transform' (mean of window).
        'stable' is False whenever the window is not yet full."""
        if not self.is_full():
            return {
                'stable': False,
                'reason': 'insufficient_history',
                'max_translation_error_m': None,
                'max_rotation_error_deg': None,
                'reference_transform': None,
            }

        transforms = [T for (_, T) in self._buffer]
        T_mean = mean_transform(transforms)

        max_t_err = 0.0
        max_r_err = 0.0
        for T in transforms:
            t_err, r_err = relative_transform_error(T_mean, T)
            max_t_err = max(max_t_err, t_err)
            max_r_err = max(max_r_err, r_err)

        stable = (max_t_err <= self.translation_thresh_m
                  and max_r_err <= self.rotation_thresh_deg)

        return {
            'stable': stable,
            'reason': None if stable else 'exceeds_variation_threshold',
            'max_translation_error_m': max_t_err,
            'max_rotation_error_deg': max_r_err,
            'reference_transform': T_mean,
        }
