from __future__ import division, print_function

import cv2
import numpy as np


class PoseEstimationResult(object):
    def __init__(self, success, rvec=None, tvec=None, reason=None):
        self.success = success
        self.rvec = rvec
        self.tvec = tvec
        self.reason = reason


def estimate_pose(object_points, image_points, camera_matrix, dist_coeffs,
                   max_distance_m=5.0):
    """Section 12: estimate C_T_G with a mature iterative PnP method.

    Validates the estimate before returning it: solvePnP must succeed, the
    pose must be finite, the board must be in front of the camera and at a
    physically plausible distance, and the rotation must be a valid
    orthonormal rotation.
    """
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

    distance = float(np.linalg.norm(tvec))
    if distance > max_distance_m:
        return PoseEstimationResult(False, reason='implausible_distance')

    R, _ = cv2.Rodrigues(rvec)
    from extrinsic_calibration_eyeInHand.transforms import is_valid_rotation_matrix
    if not is_valid_rotation_matrix(R):
        return PoseEstimationResult(False, reason='invalid_rotation')

    return PoseEstimationResult(True, rvec=rvec, tvec=tvec)


def reproject_corners(object_points, rvec, tvec, camera_matrix, dist_coeffs):
    """Section 14.1-14.2: project the known 3D corners back into the image
    using the same K/D and the pose just estimated."""
    object_points = np.ascontiguousarray(object_points, dtype=np.float64)
    projected, _ = cv2.projectPoints(object_points, rvec, tvec, camera_matrix, dist_coeffs)
    return projected.reshape(-1, 2)


def reprojection_statistics(detected_points, reprojected_points):
    """Section 14.3-14.4: per-corner Euclidean error and summary stats."""
    residuals = np.asarray(reprojected_points) - np.asarray(detected_points)
    norms = np.linalg.norm(residuals, axis=1)
    return {
        'num_corners': int(norms.shape[0]),
        'mean_error_px': float(np.mean(norms)),
        'median_error_px': float(np.median(norms)),
        'rmse_px': float(np.sqrt(np.mean(np.square(norms)))),
        'p95_error_px': float(np.percentile(norms, 95)),
        'max_error_px': float(np.max(norms)),
        'per_corner_error_px': [float(v) for v in norms],
    }


def classify_reprojection(rmse_px, config):
    """Section 14's three-tier acceptance ladder."""
    rp = config['reprojection']
    if rmse_px <= rp['preferred_rmse_px']:
        return 'preferred'
    if rmse_px <= rp['usable_rmse_px']:
        return 'usable'
    if rmse_px <= rp['reject_rmse_px']:
        return 'marginal'
    return 'reject'
