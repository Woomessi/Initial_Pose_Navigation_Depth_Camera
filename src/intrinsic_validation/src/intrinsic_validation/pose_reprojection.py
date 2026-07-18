from __future__ import division, print_function

import cv2
import numpy as np


class PoseEstimationResult(object):
    def __init__(self, success, rvec=None, tvec=None, reason=None):
        self.success = success
        self.rvec = rvec
        self.tvec = tvec
        self.reason = reason


def estimate_pose(object_points, image_points, camera_matrix, dist_coeffs):
    """Section 13: estimate the checkerboard pose with the mature iterative
    PnP method, using the factory K/D. Verifies solvePnP succeeded and that
    the board is in front of the camera; rejects obviously invalid poses."""
    object_points = np.ascontiguousarray(object_points, dtype=np.float64)
    image_points = np.ascontiguousarray(image_points, dtype=np.float64)

    if object_points.shape[0] < 4 or object_points.shape[0] != image_points.shape[0]:
        return PoseEstimationResult(False, reason='too_few_or_mismatched_points')

    try:
        ok, rvec, tvec = cv2.solvePnP(
            object_points, image_points, camera_matrix, dist_coeffs,
            flags=cv2.SOLVEPNP_ITERATIVE)
    except cv2.error:
        return PoseEstimationResult(False, reason='solvepnp_exception')

    if not ok:
        return PoseEstimationResult(False, reason='solvepnp_failed')
    if not np.all(np.isfinite(rvec)) or not np.all(np.isfinite(tvec)):
        return PoseEstimationResult(False, reason='non_finite_pose')

    z = float(tvec[2, 0])
    if z <= 0.0:
        return PoseEstimationResult(False, reason='board_behind_camera')

    return PoseEstimationResult(True, rvec=rvec, tvec=tvec)


def reproject_corners(object_points, rvec, tvec, camera_matrix, dist_coeffs):
    """Section 14: project the known 3D corners back into the image using
    the same factory K/D and the pose just estimated."""
    object_points = np.ascontiguousarray(object_points, dtype=np.float64)
    projected, _ = cv2.projectPoints(object_points, rvec, tvec, camera_matrix, dist_coeffs)
    return projected.reshape(-1, 2)


def compute_residuals(detected_points, reprojected_points):
    """du/dv defined as reprojected minus detected, per section 14."""
    residuals = np.asarray(reprojected_points) - np.asarray(detected_points)
    norms = np.linalg.norm(residuals, axis=1)
    return residuals, norms


def per_image_statistics(residuals, norms, image_points, rvec, tvec, coverage_fraction):
    """Section 15's full set of per-image metrics."""
    du = residuals[:, 0]
    dv = residuals[:, 1]

    stats = {
        'num_corners': int(norms.shape[0]),
        'mean_error_px': float(np.mean(norms)),
        'median_error_px': float(np.median(norms)),
        'rmse_px': float(np.sqrt(np.mean(np.square(norms)))),
        'p95_error_px': float(np.percentile(norms, 95)),
        'max_error_px': float(np.max(norms)),
        'mean_du_px': float(np.mean(du)),
        'mean_dv_px': float(np.mean(dv)),
        'std_du_px': float(np.std(du)),
        'std_dv_px': float(np.std(dv)),
    }

    centre = image_points.mean(axis=0)
    stats['centre_px'] = (float(centre[0]), float(centre[1]))
    stats['distance_m'] = float(np.linalg.norm(np.asarray(tvec).ravel()))
    stats['coverage_fraction'] = float(coverage_fraction)

    R, _ = cv2.Rodrigues(rvec)
    board_normal_cam = R.dot(np.array([0.0, 0.0, 1.0]))
    norm = np.linalg.norm(board_normal_cam)
    cos_tilt = np.clip(abs(board_normal_cam[2]) / (norm + 1e-12), -1.0, 1.0)
    stats['tilt_deg'] = float(np.degrees(np.arccos(cos_tilt)))

    return stats
