from __future__ import division, print_function

import math

import numpy as np


def global_error_metrics(all_norms, all_du, all_dv):
    """Section 16: global RMSE etc. computed from every individual corner
    residual pooled together, NOT by averaging per-image RMSE values."""
    all_norms = np.asarray(all_norms)
    all_du = np.asarray(all_du)
    all_dv = np.asarray(all_dv)
    return {
        'total_corners': int(all_norms.shape[0]),
        'mean_error_px': float(np.mean(all_norms)),
        'median_error_px': float(np.median(all_norms)),
        'rmse_px': float(np.sqrt(np.mean(np.square(all_norms)))),
        'p95_error_px': float(np.percentile(all_norms, 95)),
        'max_error_px': float(np.max(all_norms)),
        'mean_du_px': float(np.mean(all_du)),
        'mean_dv_px': float(np.mean(all_dv)),
        'std_du_px': float(np.std(all_du)),
        'std_dv_px': float(np.std(all_dv)),
    }


def region_key(record, image_size, grid_shape):
    w, h = image_size
    rows, cols = grid_shape
    x, y = record.centre_px
    col = min(cols - 1, max(0, int(x / w * cols)))
    row = min(rows - 1, max(0, int(y / h * rows)))
    return 'r%d_c%d' % (row, col)


def distance_key(record, edges):
    d = record.stats['distance_m']
    if d < edges[0]:
        return 'near(<%.2fm)' % edges[0]
    elif d < edges[1]:
        return 'medium(%.2f-%.2fm)' % (edges[0], edges[1])
    elif d < edges[2]:
        return 'far(%.2f-%.2fm)' % (edges[1], edges[2])
    return 'very_far(>%.2fm)' % edges[2]


def tilt_key(record, edges):
    t = record.stats['tilt_deg']
    if t < edges[0]:
        return 'front_facing(<%.0fdeg)' % edges[0]
    elif t < edges[1]:
        return 'moderate_tilt(%.0f-%.0fdeg)' % (edges[0], edges[1])
    return 'strong_tilt(>%.0fdeg)' % edges[1]


def board_size_key(record, edges):
    c = record.coverage_fraction
    if c < edges[0]:
        return 'small(<%.0f%%)' % (edges[0] * 100)
    elif c < edges[1]:
        return 'medium(%.0f-%.0f%%)' % (edges[0] * 100, edges[1] * 100)
    return 'large(>%.0f%%)' % (edges[1] * 100)


def sequence_key(record, bucket_size=5):
    start = (record.index // bucket_size) * bucket_size
    return 'frames_%03d_%03d' % (start, start + bucket_size - 1)


def group_statistics(records, key_fn):
    """Section 16: RMSE etc. per group, used for region/distance/tilt/size/
    sequence breakdowns."""
    groups = {}
    for record in records:
        key = key_fn(record)
        groups.setdefault(key, []).append(record.residual_norms)

    result = {}
    for key, norm_lists in groups.items():
        norms = np.concatenate(norm_lists) if norm_lists else np.array([])
        if norms.size == 0:
            continue
        result[key] = {
            'num_images': len(norm_lists),
            'num_corners': int(norms.shape[0]),
            'rmse_px': float(np.sqrt(np.mean(np.square(norms)))),
            'mean_error_px': float(np.mean(norms)),
            'max_error_px': float(np.max(norms)),
        }
    return result


def centre_vs_edge_rmse(regional_stats, grid_shape):
    """Compares the RMSE of the centre grid cell(s) against every edge cell,
    used both by the Warning/Fail logic and by the final summary (section
    26's 'Centre-region RMSE' / 'Edge-region RMSE')."""
    rows, cols = grid_shape
    centre_r0 = max(0, rows // 2 - 1) if rows >= 2 else 0
    centre_r1 = rows // 2
    centre_c0 = max(0, cols // 2 - 1) if cols >= 2 else 0
    centre_c1 = cols // 2

    centre_keys = set()
    for r in range(centre_r0, min(rows, centre_r1 + 1)):
        for c in range(centre_c0, min(cols, centre_c1 + 1)):
            centre_keys.add('r%d_c%d' % (r, c))

    centre_rmses, edge_rmses = [], []
    for key, stats in regional_stats.items():
        if key in centre_keys:
            centre_rmses.append(stats['rmse_px'])
        else:
            edge_rmses.append(stats['rmse_px'])

    centre_rmse = float(np.mean(centre_rmses)) if centre_rmses else None
    edge_rmse = float(np.mean(edge_rmses)) if edge_rmses else None
    return centre_rmse, edge_rmse


def coverage_completeness(dataset_manager, records):
    """Section 12: flags an incomplete dataset before the metric is trusted."""
    counts = dataset_manager.coverage_grid_counts()
    total = counts.sum()
    issues = []
    if total == 0:
        return ['no_accepted_images'], counts

    rows, cols = counts.shape
    centre_row, centre_col = rows // 2, cols // 2
    centre_fraction = counts[centre_row, centre_col] / float(total)
    if centre_fraction > 0.4:
        issues.append('most detected corners are concentrated in the image centre')

    edge_cells = set()
    edge_cells.update((0, c) for c in range(cols))
    edge_cells.update((rows - 1, c) for c in range(cols))
    edge_cells.update((r, 0) for r in range(rows))
    edge_cells.update((r, cols - 1) for r in range(rows))
    empty_edges = sum(1 for (r, c) in edge_cells if counts[r, c] == 0)
    if empty_edges > 0:
        issues.append('%d edge region(s) have almost no observations' % empty_edges)

    distances = [r.stats['distance_m'] for r in records]
    if distances and (max(distances) - min(distances)) < 0.15:
        issues.append('all board distances are similar')

    tilts = [r.stats['tilt_deg'] for r in records]
    if tilts and (max(tilts) - min(tilts)) < 10.0:
        issues.append('all board orientations are similar')

    sizes = [r.coverage_fraction for r in records]
    if sizes and (max(sizes) - min(sizes)) < 0.05:
        issues.append('the board occupies nearly the same image size in every frame')

    return issues, counts


def residual_pattern_analysis(all_points, all_residuals, image_size, principal_point):
    """Section 17: checks for radial, tangential, directional and quadrant
    residual patterns over the pooled corner observations."""
    pts = np.asarray(all_points, dtype=np.float64)
    res = np.asarray(all_residuals, dtype=np.float64)
    cx, cy = principal_point

    rel = pts - np.array([cx, cy])
    radius = np.linalg.norm(rel, axis=1)
    radial_unit = rel / (radius[:, None] + 1e-9)
    tangential_unit = np.stack([-radial_unit[:, 1], radial_unit[:, 0]], axis=1)

    radial_component = np.sum(res * radial_unit, axis=1)
    tangential_component = np.sum(res * tangential_unit, axis=1)

    findings = {}

    if radius.size > 5 and np.std(radius) > 1e-6:
        corr = float(np.corrcoef(radius, np.linalg.norm(res, axis=1))[0, 1])
    else:
        corr = 0.0
    findings['radial_correlation'] = corr
    findings['radial_pattern_detected'] = bool(corr > 0.4)

    mean_radial = float(np.mean(radial_component))
    mean_tangential = float(np.mean(tangential_component))
    findings['mean_radial_component_px'] = mean_radial
    findings['mean_tangential_component_px'] = mean_tangential
    findings['tangential_pattern_detected'] = bool(
        abs(mean_tangential) > 0.15 and abs(mean_tangential) > 2.0 * abs(mean_radial))

    mean_du = float(np.mean(res[:, 0]))
    mean_dv = float(np.mean(res[:, 1]))
    findings['mean_du_px'] = mean_du
    findings['mean_dv_px'] = mean_dv
    findings['horizontal_bias_detected'] = bool(abs(mean_du) > 0.15 and abs(mean_du) > 2.0 * abs(mean_dv))
    findings['vertical_bias_detected'] = bool(abs(mean_dv) > 0.15 and abs(mean_dv) > 2.0 * abs(mean_du))

    w, h = image_size
    quad_conditions = [
        ('top_left', (pts[:, 0] < w / 2) & (pts[:, 1] < h / 2)),
        ('top_right', (pts[:, 0] >= w / 2) & (pts[:, 1] < h / 2)),
        ('bottom_left', (pts[:, 0] < w / 2) & (pts[:, 1] >= h / 2)),
        ('bottom_right', (pts[:, 0] >= w / 2) & (pts[:, 1] >= h / 2)),
    ]
    quad_means = {}
    for name, cond in quad_conditions:
        if np.any(cond):
            quad_means[name] = (float(np.mean(res[cond, 0])), float(np.mean(res[cond, 1])))
    findings['quadrant_mean_residuals'] = quad_means

    if quad_means:
        mags = dict((k, math.hypot(v[0], v[1])) for k, v in quad_means.items())
        worst = max(mags, key=lambda k: mags[k])
        overall_mag = math.hypot(mean_du, mean_dv)
        findings['quadrant_bias_detected'] = bool(mags[worst] > 0.2 and mags[worst] > 2.0 * overall_mag)
        findings['worst_quadrant'] = worst
    else:
        findings['quadrant_bias_detected'] = False
        findings['worst_quadrant'] = None

    # Boundary-growth check: mean |residual| in the outer ring of radii vs. the inner half.
    if radius.size > 10:
        median_r = float(np.median(radius))
        inner_mask = radius <= median_r
        outer_mask = ~inner_mask
        inner_mean = float(np.mean(np.linalg.norm(res[inner_mask], axis=1))) if np.any(inner_mask) else 0.0
        outer_mean = float(np.mean(np.linalg.norm(res[outer_mask], axis=1))) if np.any(outer_mask) else 0.0
        findings['inner_half_mean_error_px'] = inner_mean
        findings['outer_half_mean_error_px'] = outer_mean
        findings['boundary_growth_detected'] = bool(
            outer_mean > 1.5 * max(inner_mean, 1e-6) and outer_mean - inner_mean > 0.1)
    else:
        findings['inner_half_mean_error_px'] = 0.0
        findings['outer_half_mean_error_px'] = 0.0
        findings['boundary_growth_detected'] = False

    return findings
