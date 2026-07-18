from __future__ import division, print_function

"""Sections 23-25: holdout validation using checkerboard mounting
consistency, and the robot-vision loop consistency check.

Throughout, `robot_transform` means B_T_X(i) for whichever moving frame X
(end-effector E or tooltip T) was selected for the session (section 5); the
math is identical either way, only the frame label differs.
"""

import numpy as np

from extrinsic_calibration.transforms import (
    invert, mean_transform, relative_transform_error, decompose)


def mounting_transform(robot_transform, b_t_c, checkerboard_transform):
    """Section 23: X_T_G(i) = inv(B_T_X(i)) . B_T_C . C_T_G(i).

    Because the checkerboard is rigidly mounted relative to the selected
    robot frame, this should be nearly constant across every holdout pose.
    """
    return invert(robot_transform).dot(b_t_c).dot(checkerboard_transform)


def mounting_consistency_report(mounting_transforms):
    """Section 23-24: mean mounting transform, per-sample translation/
    rotation error against the mean, and RMSE/max summary statistics. Uses
    the coordinate-independent relative-rotation-angle error (section 24),
    never Euler-angle subtraction.
    """
    T_mean = mean_transform(mounting_transforms)
    translation_errors = []
    rotation_errors = []
    for T in mounting_transforms:
        t_err, r_err = relative_transform_error(T_mean, T)
        translation_errors.append(t_err)
        rotation_errors.append(r_err)

    translation_errors = np.asarray(translation_errors, dtype=np.float64)
    rotation_errors = np.asarray(rotation_errors, dtype=np.float64)
    mean_t, mean_q = decompose(T_mean)

    return {
        'num_samples': len(mounting_transforms),
        'mean_mounting_translation': list(mean_t),
        'mean_mounting_quaternion': list(mean_q),
        'per_sample_translation_error_m': translation_errors.tolist(),
        'per_sample_rotation_error_deg': rotation_errors.tolist(),
        'translation_rmse_m': float(np.sqrt(np.mean(np.square(translation_errors)))),
        'translation_max_m': float(np.max(translation_errors)),
        'rotation_rmse_deg': float(np.sqrt(np.mean(np.square(rotation_errors)))),
        'rotation_max_deg': float(np.max(rotation_errors)),
        'mean_transform': T_mean,
    }


def robot_vision_loop_consistency(robot_transforms, checkerboard_transforms, b_t_c,
                                   mean_mounting_transform,
                                   checkerboard_distances_m=None,
                                   checkerboard_tilts_deg=None):
    """Section 25: compares the checkerboard pose in the robot base frame
    computed via the robot chain (B_T_X(i) . X_T_G_mean) against the vision
    chain (B_T_C . C_T_G(i)); both should locate the same physical
    checkerboard.
    """
    n = len(robot_transforms)
    translation_errors = np.zeros(n, dtype=np.float64)
    rotation_errors = np.zeros(n, dtype=np.float64)

    for i in range(n):
        b_t_g_robot = robot_transforms[i].dot(mean_mounting_transform)
        b_t_g_vision = b_t_c.dot(checkerboard_transforms[i])
        t_err, r_err = relative_transform_error(b_t_g_robot, b_t_g_vision)
        translation_errors[i] = t_err
        rotation_errors[i] = r_err

    report = {
        'num_samples': n,
        'per_sample_translation_error_m': translation_errors.tolist(),
        'per_sample_rotation_error_deg': rotation_errors.tolist(),
        'mean_translation_error_m': float(np.mean(translation_errors)),
        'median_translation_error_m': float(np.median(translation_errors)),
        'translation_rmse_m': float(np.sqrt(np.mean(np.square(translation_errors)))),
        'translation_max_m': float(np.max(translation_errors)),
        'mean_rotation_error_deg': float(np.mean(rotation_errors)),
        'median_rotation_error_deg': float(np.median(rotation_errors)),
        'rotation_rmse_deg': float(np.sqrt(np.mean(np.square(rotation_errors)))),
        'rotation_max_deg': float(np.max(rotation_errors)),
    }

    if checkerboard_distances_m is not None:
        report['error_vs_distance'] = list(zip(
            [float(d) for d in checkerboard_distances_m],
            translation_errors.tolist()))
    if checkerboard_tilts_deg is not None:
        report['error_vs_tilt'] = list(zip(
            [float(t) for t in checkerboard_tilts_deg],
            translation_errors.tolist()))

    return report


def repeatability_report(b_t_c_a, b_t_c_b):
    """Section 28: compares two independently-computed B_T_C estimates."""
    t_err, r_err = relative_transform_error(b_t_c_a, b_t_c_b)
    return {
        'translation_difference_m': t_err,
        'rotation_difference_deg': r_err,
    }
