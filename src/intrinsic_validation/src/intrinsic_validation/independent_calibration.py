from __future__ import division, print_function

import random

import cv2
import numpy as np

from intrinsic_validation import global_analysis, pose_reprojection


class IndependentCalibrationResult(object):
    def __init__(self):
        self.candidate_camera_matrix = None
        self.candidate_dist_coeffs = None
        self.calibration_rms = None
        self.fx_diff_pct = None
        self.fy_diff_pct = None
        self.cx_diff_px = None
        self.cy_diff_px = None
        self.dist_coeff_diff = None
        self.factory_holdout_rmse = None
        self.candidate_holdout_rmse = None
        self.holdout_improvement_pct = None
        self.train_indices = []
        self.holdout_indices = []


def split_dataset(records, image_size, train_fraction, grid_shape, distance_edges, seed=1234):
    """Section 19: splits accepted frames into calibration/holdout subsets
    while preserving geometric diversity, by stratifying on image region and
    distance bucket before splitting each stratum."""
    strata = {}
    for i, r in enumerate(records):
        key = (global_analysis.region_key(r, image_size, grid_shape),
               global_analysis.distance_key(r, distance_edges))
        strata.setdefault(key, []).append(i)

    rng = random.Random(seed)
    train_idx, holdout_idx = [], []
    for idxs in strata.values():
        idxs = list(idxs)
        rng.shuffle(idxs)
        n_train = max(1, int(round(len(idxs) * train_fraction)))
        train_idx += idxs[:n_train]
        holdout_idx += idxs[n_train:]

    if not holdout_idx and len(train_idx) > 1:
        holdout_idx.append(train_idx.pop())

    return sorted(train_idx), sorted(holdout_idx)


def calibrate_candidate(object_points_template, per_frame_corners, image_size):
    object_points_list = [object_points_template.astype(np.float32) for _ in per_frame_corners]
    image_points_list = [c.astype(np.float32) for c in per_frame_corners]
    rms, camera_matrix, dist_coeffs, _rvecs, _tvecs = cv2.calibrateCamera(
        object_points_list, image_points_list, image_size, None, None)
    return rms, camera_matrix, dist_coeffs


def compare_parameters(factory_K, factory_D, candidate_K, candidate_D):
    fx_f, fy_f = factory_K[0, 0], factory_K[1, 1]
    cx_f, cy_f = factory_K[0, 2], factory_K[1, 2]
    fx_c, fy_c = candidate_K[0, 0], candidate_K[1, 1]
    cx_c, cy_c = candidate_K[0, 2], candidate_K[1, 2]

    diff = {
        'fx_diff_pct': float((fx_c - fx_f) / fx_f * 100.0) if fx_f != 0 else None,
        'fy_diff_pct': float((fy_c - fy_f) / fy_f * 100.0) if fy_f != 0 else None,
        'cx_diff_px': float(cx_c - cx_f),
        'cy_diff_px': float(cy_c - cy_f),
    }
    n = min(factory_D.ravel().shape[0], candidate_D.ravel().shape[0])
    diff['dist_coeff_diff'] = (candidate_D.ravel()[:n] - factory_D.ravel()[:n]).tolist()
    return diff


def evaluate_holdout(object_points, holdout_corners, camera_matrix, dist_coeffs):
    all_norms = []
    for corners in holdout_corners:
        pose = pose_reprojection.estimate_pose(object_points, corners, camera_matrix, dist_coeffs)
        if not pose.success:
            continue
        reproj = pose_reprojection.reproject_corners(
            object_points, pose.rvec, pose.tvec, camera_matrix, dist_coeffs)
        _, norms = pose_reprojection.compute_residuals(corners, reproj)
        all_norms.append(norms)
    if not all_norms:
        return None
    all_norms = np.concatenate(all_norms)
    return float(np.sqrt(np.mean(np.square(all_norms))))


def run(records, object_points_template, factory_K, factory_D, image_size, config):
    """Section 19's full secondary-diagnostic pipeline. Returns None when
    there isn't enough data for a meaningful independent estimate -- the
    caller must treat that as 'diagnostic skipped', not as a failure."""
    ic_cfg = config['independent_calibration']
    if not ic_cfg['enabled'] or len(records) < ic_cfg['min_images_required']:
        return None

    grid_shape = (config['coverage_grid']['rows'], config['coverage_grid']['cols'])
    distance_edges = config['distance_buckets_m']

    train_idx, holdout_idx = split_dataset(
        records, image_size, ic_cfg['train_fraction'], grid_shape, distance_edges)
    if len(train_idx) < 6 or len(holdout_idx) < 2:
        return None

    result = IndependentCalibrationResult()
    result.train_indices = train_idx
    result.holdout_indices = holdout_idx

    train_corners = [records[i].corners for i in train_idx]
    holdout_corners = [records[i].corners for i in holdout_idx]

    rms, cand_K, cand_D = calibrate_candidate(object_points_template, train_corners, image_size)
    result.calibration_rms = float(rms)
    result.candidate_camera_matrix = cand_K
    result.candidate_dist_coeffs = cand_D

    diff = compare_parameters(factory_K, factory_D, cand_K, cand_D)
    result.fx_diff_pct = diff['fx_diff_pct']
    result.fy_diff_pct = diff['fy_diff_pct']
    result.cx_diff_px = diff['cx_diff_px']
    result.cy_diff_px = diff['cy_diff_px']
    result.dist_coeff_diff = diff['dist_coeff_diff']

    result.factory_holdout_rmse = evaluate_holdout(
        object_points_template, holdout_corners, factory_K, factory_D)
    result.candidate_holdout_rmse = evaluate_holdout(
        object_points_template, holdout_corners, cand_K, cand_D)

    if result.factory_holdout_rmse and result.candidate_holdout_rmse is not None \
            and result.factory_holdout_rmse > 1e-9:
        result.holdout_improvement_pct = float(
            (result.factory_holdout_rmse - result.candidate_holdout_rmse) /
            result.factory_holdout_rmse * 100.0)

    return result
