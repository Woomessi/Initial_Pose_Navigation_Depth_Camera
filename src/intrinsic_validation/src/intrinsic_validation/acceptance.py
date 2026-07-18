from __future__ import division, print_function

from intrinsic_validation import global_analysis


_LEVEL_ORDER = {'Pass': 0, 'Warning': 1, 'Fail': 2}


def _worse(a, b):
    return a if _LEVEL_ORDER[a] >= _LEVEL_ORDER[b] else b


def classify_result(num_accepted, global_stats, per_image_stats_list, regional_stats,
                     coverage_issues, pattern_findings, independent_result,
                     repeatability_ok, config):
    """Implements the engineering acceptance criteria of section 20 and
    feeds the final decision logic of section 25. Returns
    (level, reasons, extra) where level is one of 'Pass'/'Warning'/'Fail'."""
    ac = config['acceptance_criteria']
    acq = config['acquisition']
    ic_cfg = config['independent_calibration']
    grid_shape = (config['coverage_grid']['rows'], config['coverage_grid']['cols'])

    level = 'Pass'
    reasons = []

    rmse = global_stats['rmse_px']
    p95 = global_stats['p95_error_px']
    per_image_rmses = [s['rmse_px'] for s in per_image_stats_list]
    n_images = max(1, len(per_image_rmses))

    fail_per_image = [r for r in per_image_rmses if r >= ac['fail_per_image_rmse_px']]
    warn_per_image = [r for r in per_image_rmses
                       if ac['pass_per_image_rmse_px'] <= r < ac['fail_per_image_rmse_px']]

    has_strong_pattern = bool(
        pattern_findings.get('radial_pattern_detected') or
        pattern_findings.get('tangential_pattern_detected') or
        pattern_findings.get('quadrant_bias_detected') or
        pattern_findings.get('boundary_growth_detected'))
    has_mild_directional_bias = bool(
        pattern_findings.get('horizontal_bias_detected') or
        pattern_findings.get('vertical_bias_detected'))

    holdout_improvement = independent_result.holdout_improvement_pct if independent_result else None

    centre_rmse, edge_rmse = (None, None)
    if regional_stats:
        centre_rmse, edge_rmse = global_analysis.centre_vs_edge_rmse(regional_stats, grid_shape)

    # ---- Fail conditions (section 20) ----
    if num_accepted < acq['min_accepted_images'] * 0.5:
        level = _worse(level, 'Fail')
        reasons.append('Far too few accepted images (%d)' % num_accepted)

    if rmse > ac['fail_rmse_px']:
        level = _worse(level, 'Fail')
        reasons.append('Global RMSE %.3f px exceeds the fail threshold (%.2f px)' %
                        (rmse, ac['fail_rmse_px']))

    if len(fail_per_image) > max(1, int(0.15 * n_images)):
        level = _worse(level, 'Fail')
        reasons.append('%d image(s) exceed %.2f px RMSE' %
                        (len(fail_per_image), ac['fail_per_image_rmse_px']))

    if has_strong_pattern:
        level = _worse(level, 'Fail')
        reasons.append('Residual vectors show a strong systematic (radial/tangential/'
                        'quadrant/boundary-growth) pattern')

    if regional_stats:
        bad_regions = [k for k, v in regional_stats.items()
                        if v['num_corners'] >= 20 and v['rmse_px'] > ac['fail_rmse_px']]
        if bad_regions:
            level = _worse(level, 'Fail')
            reasons.append('Region(s) %s consistently exceed the fail RMSE threshold' %
                            ', '.join(sorted(bad_regions)))

    if repeatability_ok is False:
        level = _worse(level, 'Fail')
        reasons.append('Result was not repeatable across an independently collected second dataset')

    if holdout_improvement is not None and holdout_improvement > ic_cfg['holdout_improvement_significant_pct']:
        level = _worse(level, 'Fail')
        reasons.append('Independently estimated model improves holdout RMSE by %.1f%%, '
                        'a large repeatable gain over the factory model' % holdout_improvement)

    # ---- Warning conditions (section 20) ----
    if ac['pass_rmse_px'] < rmse <= ac['warn_rmse_px']:
        level = _worse(level, 'Warning')
        reasons.append('Global RMSE %.3f px is in the warning band' % rmse)

    if p95 > ac['pass_p95_px']:
        level = _worse(level, 'Warning')
        reasons.append('Global 95th-percentile error %.3f px exceeds %.2f px' %
                        (p95, ac['pass_p95_px']))

    if warn_per_image:
        level = _worse(level, 'Warning')
        reasons.append('%d image(s) have RMSE between %.2f and %.2f px' %
                        (len(warn_per_image), ac['pass_per_image_rmse_px'], ac['fail_per_image_rmse_px']))

    if coverage_issues:
        level = _worse(level, 'Warning')
        reasons.append('Dataset coverage incomplete: %s' % '; '.join(coverage_issues))

    if has_mild_directional_bias and not has_strong_pattern:
        level = _worse(level, 'Warning')
        reasons.append('A mild directional residual bias was detected')

    if centre_rmse is not None and edge_rmse is not None:
        if edge_rmse > 1.5 * max(centre_rmse, 1e-6) and edge_rmse - centre_rmse > 0.15:
            level = _worse(level, 'Warning')
            reasons.append('Edge-region RMSE (%.3f px) is noticeably larger than '
                            'centre-region RMSE (%.3f px)' % (edge_rmse, centre_rmse))

    if holdout_improvement is not None and \
            ic_cfg['holdout_improvement_small_pct'] < holdout_improvement <= ic_cfg['holdout_improvement_significant_pct']:
        level = _worse(level, 'Warning')
        reasons.append('Independently estimated model improves holdout RMSE by %.1f%% '
                        '(noticeable but not decisive)' % holdout_improvement)

    if num_accepted < acq['min_accepted_images']:
        level = _worse(level, 'Warning')
        reasons.append('Only %d images accepted (target >= %d)' %
                        (num_accepted, acq['min_accepted_images']))

    if repeatability_ok is None:
        reasons.append('Repeatability against a second independent dataset was not evaluated '
                        'in this session (see section 21)')

    if level == 'Pass' and not reasons:
        reasons.append('All acceptance criteria were satisfied')

    extra = {'centre_rmse_px': centre_rmse, 'edge_rmse_px': edge_rmse}
    return level, reasons, extra


def recommendation_for_level(level):
    if level == 'Pass':
        return ('Factory parameters accepted',
                'Proceed to eye-to-hand calibration using the published D455 '
                'color-camera intrinsics. Do not overwrite the factory calibration.')
    if level == 'Warning':
        return ('Factory parameters provisionally accepted',
                'Usable, but dataset/spatial coverage or per-image consistency is '
                'incomplete. Repeat the validation with a more diverse dataset before '
                'final hand-eye calibration.')
    return ('Factory parameters rejected (pending further investigation)',
            'Do not immediately overwrite the D455 calibration. Rule out checkerboard '
            'deformation, incorrect board dimensions, wrong topic/CameraInfo, resolution '
            'mismatch, corner-detection errors and raw-vs-rectified confusion, then run a '
            'separate, controlled recalibration procedure if the systematic error persists.')
