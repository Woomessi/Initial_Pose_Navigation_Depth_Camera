from __future__ import division, print_function

import cv2
import numpy as np


class ImageQualityEvaluator(object):
    """Section 11.8-11.9: blur and exposure checks used to gate checkerboard
    detections before they are trusted for pose estimation."""

    def __init__(self, config):
        iq = config['image_quality']
        self.blur_var_min = iq['blur_laplacian_var_min']
        self.underexposed_mean_max = iq['underexposed_mean_max']
        self.overexposed_mean_min = iq['overexposed_mean_min']
        self.saturated_fraction_max = iq['saturated_pixel_fraction_max']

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
        metrics['acceptable'] = not (metrics['blurred'] or metrics['underexposed']
                                      or metrics['overexposed'])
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
