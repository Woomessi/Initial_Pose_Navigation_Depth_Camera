from __future__ import division, print_function

import cv2
import numpy as np


def build_object_points(inner_corners_x, inner_corners_y, square_size_m):
    """Section 8: builds the checkerboard's 3D model on the Z_G=0 plane, in
    the same row-major order returned by cv2.findChessboardCorners for a
    pattern_size == (inner_corners_x, inner_corners_y):

        objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square_size_m

    The first point is the origin; X follows the inner_corners_x direction,
    Y follows the inner_corners_y direction, Z is perpendicular to the board.
    """
    n = inner_corners_x * inner_corners_y
    objp = np.zeros((n, 3), dtype=np.float64)
    grid = np.mgrid[0:inner_corners_x, 0:inner_corners_y].T.reshape(-1, 2)
    objp[:, 0] = grid[:, 0] * square_size_m
    objp[:, 1] = grid[:, 1] * square_size_m
    return objp


def pattern_size(config):
    cb = config['checkerboard']
    return (cb['inner_corners_x'], cb['inner_corners_y'])


def expected_corner_count(config):
    cb = config['checkerboard']
    return cb['inner_corners_x'] * cb['inner_corners_y']


def _to_int(pt):
    return (int(round(pt[0])), int(round(pt[1])))


def draw_ordering_debug(image, corners, pat_size):
    """Marks the origin, last corner and assumed X/Y directions so the
    corner order used to build the 3D points (section 11.11) can be visually
    confirmed before trusting the dataset."""
    img = image.copy()
    n = corners.shape[0]
    cols = pat_size[0]

    first = corners[0]
    last = corners[-1]
    second = corners[1] if n > 1 else first
    below_first = corners[cols] if n > cols else first

    cv2.circle(img, _to_int(first), 10, (0, 0, 255), 2)
    cv2.circle(img, _to_int(last), 10, (255, 0, 0), 2)
    cv2.arrowedLine(img, _to_int(first), _to_int(second), (0, 255, 0), 2, tipLength=0.3)
    cv2.arrowedLine(img, _to_int(first), _to_int(below_first), (0, 255, 255), 2, tipLength=0.3)
    cv2.putText(img, 'origin=red  X=green  Y=yellow  last=blue',
                (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return img


class DetectionResult(object):
    def __init__(self, found, corners=None, reason=None):
        self.found = found
        self.corners = corners
        self.reason = reason


def detect_checkerboard(gray_image, config):
    """Sections 11.1-11.7: full-pattern search, subpixel refinement and
    boundary/margin checks. `gray_image` must already be single-channel."""
    pat_size = pattern_size(config)
    expected = expected_corner_count(config)

    flags = (cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE
              | cv2.CALIB_CB_FAST_CHECK)
    found, corners = cv2.findChessboardCorners(gray_image, pat_size, flags=flags)
    if not found:
        return DetectionResult(False, reason='pattern_not_found')

    if corners.shape[0] != expected:
        return DetectionResult(False, reason='unexpected_corner_count')

    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    corners = cv2.cornerSubPix(gray_image, corners, (11, 11), (-1, -1), criteria)
    corners = corners.reshape(-1, 2)

    if corners.shape[0] != expected:
        return DetectionResult(False, reason='subpixel_refine_changed_count')

    h, w = gray_image.shape[:2]
    margin = config['checkerboard']['min_corner_margin_px']
    x_min, y_min = corners[:, 0].min(), corners[:, 1].min()
    x_max, y_max = corners[:, 0].max(), corners[:, 1].max()
    if x_min < margin or y_min < margin or x_max > (w - margin) or y_max > (h - margin):
        return DetectionResult(False, corners=corners, reason='too_close_to_boundary')

    coverage = ((x_max - x_min) * (y_max - y_min)) / float(w * h)
    if coverage < config['checkerboard']['min_board_coverage_fraction']:
        return DetectionResult(False, corners=corners, reason='board_too_small_in_image')

    return DetectionResult(True, corners=corners)


def coverage_fraction(corners, image_shape):
    h, w = image_shape[:2]
    x_min, y_min = corners[:, 0].min(), corners[:, 1].min()
    x_max, y_max = corners[:, 0].max(), corners[:, 1].max()
    return ((x_max - x_min) * (y_max - y_min)) / float(w * h)
