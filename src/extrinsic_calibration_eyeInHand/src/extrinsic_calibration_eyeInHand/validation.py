from __future__ import division, print_function

"""Sections 23-25: holdout validation using checkerboard WORLD-consistency,
and the camera-frame robot-vision loop consistency check.

This is the eye-in-hand mirror of the eye-to-hand package's validation.py.
There, the checkerboard moved with the robot, so the quantity expected to
stay constant across holdout poses was the checkerboard's pose in the
robot's moving hand frame (X_T_G). Here, the checkerboard is rigidly fixed
to a stand outside the robot, so the quantity expected to stay constant is
instead the checkerboard's pose in the robot BASE frame (B_T_G); see
section 23. Because that flips which frame is "the constant one", the
robot-vision loop check (section 25) is correspondingly performed in the
CAMERA frame rather than the base frame -- see the docstring on
robot_vision_loop_consistency below.

Throughout, `robot_transform` means B_T_H(i) for whichever hand frame H
(end-effector E or tooltip T) was selected for the session (section 5), and
`h_t_c` means the calibration result H_T_C.
"""

import numpy as np

from extrinsic_calibration_eyeInHand.transforms import (
    invert, mean_transform, relative_transform_error, decompose)


def world_checkerboard_transform(robot_transform, h_t_c, checkerboard_transform):
    """Section 23: B_T_G(i) = B_T_H(i) . H_T_C . C_T_G(i).

    Because the checkerboard is rigidly mounted on a fixed external stand,
    this should be nearly constant across every holdout pose -- unlike the
    eye-to-hand case, there is no inverse of the robot transform here: the
    robot chain runs forward from the (fixed) base, through the (moving)
    hand, through the (fixed-relative-to-hand) camera, out to the
    (fixed-in-world) checkerboard.
    """
    return robot_transform.dot(h_t_c).dot(checkerboard_transform)


def world_consistency_report(world_transforms):
    """Section 23-24: mean world-fixed checkerboard transform, per-sample
    translation/rotation error against the mean, and RMSE/max summary
    statistics. Uses the coordinate-independent relative-rotation-angle
    error (section 24), never Euler-angle subtraction.
    """
    T_mean = mean_transform(world_transforms)
    translation_errors = []
    rotation_errors = []
    for T in world_transforms:
        t_err, r_err = relative_transform_error(T_mean, T)
        translation_errors.append(t_err)
        rotation_errors.append(r_err)

    translation_errors = np.asarray(translation_errors, dtype=np.float64)
    rotation_errors = np.asarray(rotation_errors, dtype=np.float64)
    mean_t, mean_q = decompose(T_mean)

    return {
        'num_samples': len(world_transforms),
        'mean_checkerboard_world_translation': list(mean_t),
        'mean_checkerboard_world_quaternion': list(mean_q),
        'per_sample_translation_error_m': translation_errors.tolist(),
        'per_sample_rotation_error_deg': rotation_errors.tolist(),
        'translation_rmse_m': float(np.sqrt(np.mean(np.square(translation_errors)))),
        'translation_max_m': float(np.max(translation_errors)),
        'rotation_rmse_deg': float(np.sqrt(np.mean(np.square(rotation_errors)))),
        'rotation_max_deg': float(np.max(rotation_errors)),
        'mean_transform': T_mean,
    }


def robot_vision_loop_consistency(robot_transforms, checkerboard_transforms, h_t_c,
                                   mean_world_checkerboard_transform,
                                   checkerboard_distances_m=None,
                                   checkerboard_tilts_deg=None):
    """Section 25: compares the checkerboard pose PREDICTED from robot
    kinematics + the calibration + the known world-fixed checkerboard
    location, against the checkerboard pose actually OBSERVED by the
    camera -- both expressed in the CAMERA frame.

    This is the eye-in-hand mirror of the eye-to-hand package's
    robot_vision_loop_consistency, which compared two chains in the BASE
    frame (because there, the checkerboard moved with the robot and the
    camera was fixed). Here the checkerboard does not move, so comparing in
    the base frame would just re-derive the section-23 world-consistency
    check; comparing in the camera frame instead directly tests whether
    "robot pose + calibration" can predict what the (moving) camera should
    see, which is the more physically meaningful loop for a moving camera.

        C_T_G_predicted(i) = inverse(B_T_H(i) . H_T_C) . B_T_G_mean
        C_T_G_observed(i)  = C_T_G(i)
    """
    n = len(robot_transforms)
    translation_errors = np.zeros(n, dtype=np.float64)
    rotation_errors = np.zeros(n, dtype=np.float64)

    for i in range(n):
        b_t_c_i = robot_transforms[i].dot(h_t_c)
        c_t_g_predicted = invert(b_t_c_i).dot(mean_world_checkerboard_transform)
        c_t_g_observed = checkerboard_transforms[i]
        t_err, r_err = relative_transform_error(c_t_g_predicted, c_t_g_observed)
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


def repeatability_report(h_t_c_a, h_t_c_b):
    """Section 28: compares two independently-computed H_T_C estimates."""
    t_err, r_err = relative_transform_error(h_t_c_a, h_t_c_b)
    return {
        'translation_difference_m': t_err,
        'rotation_difference_deg': r_err,
    }
