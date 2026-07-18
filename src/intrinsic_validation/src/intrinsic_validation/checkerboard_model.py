from __future__ import division, print_function

import cv2
import numpy as np


def build_object_points(inner_corners_x, inner_corners_y, square_size_m):
    """Builds the checkerboard's 3D model points on the Z=0 plane, in the
    same row-major order that cv2.findChessboardCorners returns image
    points (section 7). This is the standard OpenCV convention:

        objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)

    for a pattern_size == (cols, rows) == (inner_corners_x, inner_corners_y).
    """
    n = inner_corners_x * inner_corners_y
    objp = np.zeros((n, 3), dtype=np.float64)
    grid = np.mgrid[0:inner_corners_x, 0:inner_corners_y].T.reshape(-1, 2)
    objp[:, 0] = grid[:, 0] * square_size_m
    objp[:, 1] = grid[:, 1] * square_size_m
    return objp


def _to_int(pt):
    return (int(round(pt[0])), int(round(pt[1])))


def draw_ordering_debug(image, corners, pattern_size):
    """Marks the origin, last corner, and assumed X/Y directions so the
    operator can visually confirm point ordering before trusting the
    dataset (section 7's mandatory visual check)."""
    img = image.copy()
    n = corners.shape[0]
    cols = pattern_size[0]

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
