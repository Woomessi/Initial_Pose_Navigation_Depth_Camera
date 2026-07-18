from __future__ import division, print_function

import cv2
import numpy as np


class DetectionResult(object):
    def __init__(self, found, corners=None, image_size=None, reason=None):
        self.found = found
        # Nx2 float64 subpixel corners, row-major, never rounded (section 10).
        self.corners = corners
        self.image_size = image_size  # (width, height)
        self.reason = reason
        self.margin_ok = False
        self.coverage_fraction = 0.0
        self.coverage_ok = False
        self.centre = None


class CheckerboardDetector(object):
    """The checkerboard detector component (section 23): detects the full
    pattern, refines to subpixel precision, verifies the corner count, and
    computes board coverage / boundary-margin metrics. Uses only mature
    OpenCV 3.x functions (findChessboardCorners + cornerSubPix); it never
    calls the OpenCV-4-only findChessboardCornersSB."""

    def __init__(self, inner_corners_x, inner_corners_y,
                 min_coverage_fraction, min_margin_px):
        self.pattern_size = (int(inner_corners_x), int(inner_corners_y))
        self.expected_corner_count = int(inner_corners_x) * int(inner_corners_y)
        self.min_coverage_fraction = min_coverage_fraction
        self.min_margin_px = min_margin_px

        self._find_flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
        self._subpix_criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
        self._subpix_win = (11, 11)

    def detect(self, bgr_image):
        gray = cv2.cvtColor(bgr_image, cv2.COLOR_BGR2GRAY)
        h, w = gray.shape[:2]

        found, corners = cv2.findChessboardCorners(gray, self.pattern_size, self._find_flags)
        if not found or corners is None:
            return DetectionResult(False, image_size=(w, h), reason='pattern_not_found')

        # Reject silently-wrong corner counts instead of trusting `found`
        # blindly (section 10: "must not silently accept an unexpected
        # number of corners").
        if corners.shape[0] != self.expected_corner_count:
            return DetectionResult(False, image_size=(w, h), reason='unexpected_corner_count')

        refined = cv2.cornerSubPix(
            gray, corners, self._subpix_win, (-1, -1), self._subpix_criteria)
        pts = refined.reshape(-1, 2).astype(np.float64)

        result = DetectionResult(True, corners=pts, image_size=(w, h), reason=None)
        result.margin_ok = bool(
            np.all(pts[:, 0] >= self.min_margin_px) and
            np.all(pts[:, 0] <= w - self.min_margin_px) and
            np.all(pts[:, 1] >= self.min_margin_px) and
            np.all(pts[:, 1] <= h - self.min_margin_px))
        result.coverage_fraction = self.compute_coverage(pts, w, h)
        result.coverage_ok = result.coverage_fraction >= self.min_coverage_fraction
        result.centre = pts.mean(axis=0)
        return result

    @staticmethod
    def compute_coverage(pts, width, height):
        x_min, y_min = pts[:, 0].min(), pts[:, 1].min()
        x_max, y_max = pts[:, 0].max(), pts[:, 1].max()
        board_area = max(0.0, x_max - x_min) * max(0.0, y_max - y_min)
        image_area = float(width * height)
        return board_area / image_area if image_area > 0 else 0.0

    def draw_corners(self, bgr_image, corners):
        img = bgr_image.copy()
        cv2.drawChessboardCorners(
            img, self.pattern_size, corners.reshape(-1, 1, 2).astype(np.float32), True)
        return img
