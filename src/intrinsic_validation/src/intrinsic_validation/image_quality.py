from __future__ import division, print_function

import cv2
import numpy as np


REJECTION_REASONS = (
    'pattern_not_found',
    'unexpected_corner_count',
    'corner_too_close_to_boundary',
    'insufficient_board_coverage',
    'motion_blur',
    'overexposed',
    'underexposed',
    'pose_too_similar_to_recent',
    'unstable_pnp_pose',
    'pnp_failed',
    'other',
)


class ImageQualityEvaluator(object):
    """The image-quality evaluator component (section 23). Implements the
    blur/exposure checks from section 11; boundary and coverage rejection
    are evaluated from the CheckerboardDetector result, and duplicate-pose
    rejection is evaluated by the DatasetManager, so this class focuses on
    what can be measured from pixel statistics alone."""

    def __init__(self, blur_var_min, underexposed_mean_max, overexposed_mean_min,
                 saturated_fraction_max):
        self.blur_var_min = blur_var_min
        self.underexposed_mean_max = underexposed_mean_max
        self.overexposed_mean_min = overexposed_mean_min
        self.saturated_fraction_max = saturated_fraction_max

    def evaluate(self, gray_image, corners=None):
        metrics = {}

        blur_var = float(cv2.Laplacian(gray_image, cv2.CV_64F).var())
        metrics['blur_variance'] = blur_var
        metrics['blurred'] = blur_var < self.blur_var_min

        roi = self._board_roi(gray_image, corners)

        mean_intensity = float(roi.mean())
        saturated_low = float(np.mean(roi <= 5))
        saturated_high = float(np.mean(roi >= 250))

        metrics['mean_intensity'] = mean_intensity
        metrics['saturated_low_fraction'] = saturated_low
        metrics['saturated_high_fraction'] = saturated_high
        metrics['underexposed'] = bool(
            mean_intensity < self.underexposed_mean_max or
            saturated_low > self.saturated_fraction_max)
        metrics['overexposed'] = bool(
            mean_intensity > self.overexposed_mean_min or
            saturated_high > self.saturated_fraction_max)

        return metrics

    @staticmethod
    def _board_roi(gray_image, corners):
        if corners is None:
            return gray_image
        h, w = gray_image.shape[:2]
        x_min = int(max(0, corners[:, 0].min()))
        x_max = int(min(w, corners[:, 0].max()))
        y_min = int(max(0, corners[:, 1].min()))
        y_max = int(min(h, corners[:, 1].max()))
        if x_max <= x_min or y_max <= y_min:
            return gray_image
        return gray_image[y_min:y_max, x_min:x_max]
