from __future__ import division, print_function

from extrinsic_calibration_eyeInHand.transforms import relative_transform_error


class DuplicateChecker(object):
    """Section 19: rejects/warns about a new sample when it is nearly
    identical (both translation AND rotation) to any existing sample, and
    tracks whether the collected set is orientation-diverse.

    Compares ROBOT poses (B_T_H), not camera/checkerboard poses: because
    the D455 is rigidly mounted on the hand frame H, robot-pose diversity
    is a direct, reliable proxy for camera-viewpoint diversity relative to
    the (fixed) checkerboard -- the same reasoning the eye-to-hand package
    uses, just with the roles of camera and checkerboard swapped.
    """

    def __init__(self, translation_thresh_m, rotation_thresh_deg):
        self.translation_thresh_m = translation_thresh_m
        self.rotation_thresh_deg = rotation_thresh_deg
        self._robot_transforms = []

    def check(self, candidate_robot_transform):
        """Returns (is_duplicate, closest_translation_error_m,
        closest_rotation_error_deg) against every previously accepted
        sample's robot transform."""
        closest_t = None
        closest_r = None
        is_duplicate = False
        for T in self._robot_transforms:
            t_err, r_err = relative_transform_error(T, candidate_robot_transform)
            if closest_t is None or (t_err < closest_t and r_err < closest_r):
                closest_t, closest_r = t_err, r_err
            if t_err < self.translation_thresh_m and r_err < self.rotation_thresh_deg:
                is_duplicate = True
        return is_duplicate, closest_t, closest_r

    def add(self, robot_transform):
        self._robot_transforms.append(robot_transform)

    def orientation_diversity_deg(self):
        """A coarse diversity metric (section 19's "narrow orientation
        range" warning): the maximum pairwise relative rotation angle among
        all accepted samples. A small value over many samples indicates a
        poorly-conditioned, rotation-starved dataset."""
        n = len(self._robot_transforms)
        if n < 2:
            return 0.0
        max_angle = 0.0
        for i in range(n):
            for j in range(i + 1, n):
                _, r_err = relative_transform_error(
                    self._robot_transforms[i], self._robot_transforms[j])
                max_angle = max(max_angle, r_err)
        return max_angle
