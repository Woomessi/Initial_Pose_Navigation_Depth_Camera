from __future__ import division, print_function

"""Section 26: Pass/Warning/Fail engineering acceptance criteria, and
section 30: saving the final calibration result with an unambiguous
labeling of the transform direction.
"""

import datetime
import os

from extrinsic_calibration import utils
from extrinsic_calibration.transforms import decompose, invert


def classify_calibration(metrics, config):
    """`metrics` must contain:
        num_calibration_samples, num_holdout_samples,
        calibration_reprojection_rmse_px (mean over accepted samples),
        holdout_translation_rmse_mm, holdout_rotation_rmse_deg

    Returns (verdict, reasons) where verdict is 'Pass' / 'Warning' / 'Fail'
    and reasons is a list of human-readable strings explaining the verdict.
    """
    ac = config['acceptance_criteria']
    acq = config['acquisition']
    holdout_cfg = config['holdout']

    fail_reasons = []
    warn_reasons = []

    if metrics['num_calibration_samples'] < acq['min_samples']:
        fail_reasons.append(
            'Only %d calibration samples (need >= %d)' %
            (metrics['num_calibration_samples'], acq['min_samples']))

    if metrics['num_holdout_samples'] < holdout_cfg['min_holdout_samples']:
        fail_reasons.append(
            'Only %d holdout samples (need >= %d)' %
            (metrics['num_holdout_samples'], holdout_cfg['min_holdout_samples']))

    t_rmse = metrics['holdout_translation_rmse_mm']
    r_rmse = metrics['holdout_rotation_rmse_deg']

    if t_rmse > ac['warn_translation_mm']:
        fail_reasons.append(
            'Holdout translation RMSE %.2f mm exceeds the %.1f mm fail threshold' %
            (t_rmse, ac['warn_translation_mm']))
    elif t_rmse > ac['pass_translation_mm']:
        warn_reasons.append(
            'Holdout translation RMSE %.2f mm is between the pass (%.1f mm) and '
            'fail (%.1f mm) thresholds' % (t_rmse, ac['pass_translation_mm'], ac['warn_translation_mm']))

    if r_rmse > ac['warn_rotation_deg']:
        fail_reasons.append(
            'Holdout rotation RMSE %.3f deg exceeds the %.1f deg fail threshold' %
            (r_rmse, ac['warn_rotation_deg']))
    elif r_rmse > ac['pass_rotation_deg']:
        warn_reasons.append(
            'Holdout rotation RMSE %.3f deg is between the pass (%.2f deg) and '
            'fail (%.1f deg) thresholds' % (r_rmse, ac['pass_rotation_deg'], ac['warn_rotation_deg']))

    reproj = metrics.get('calibration_reprojection_rmse_px')
    if reproj is not None:
        if reproj > 1.0:
            fail_reasons.append('Mean calibration-sample reprojection RMSE %.2f px exceeds 1.0 px' % reproj)
        elif reproj > ac['pass_reprojection_rmse_px']:
            warn_reasons.append(
                'Mean calibration-sample reprojection RMSE %.2f px exceeds the %.1f px pass '
                'threshold' % (reproj, ac['pass_reprojection_rmse_px']))

    if fail_reasons:
        return 'Fail', fail_reasons + warn_reasons
    if warn_reasons:
        return 'Warning', warn_reasons
    return 'Pass', ['All engineering acceptance criteria met.']


def save_calibration_result(output_dir, b_t_c, metadata):
    """Section 30: saves B_T_C (and its inverse C_T_B) with an unambiguous
    label of each direction, plus every piece of provenance metadata.
    Never call both directions 'camera extrinsic' without qualification.
    """
    utils.ensure_dir(output_dir)
    c_t_b = invert(b_t_c)

    b_t_c_t, b_t_c_q = decompose(b_t_c)
    c_t_b_t, c_t_b_q = decompose(c_t_b)

    data = dict(metadata)
    data['calibration_date'] = datetime.datetime.now().isoformat()
    data['B_T_C'] = {
        'description': 'Transforms a point from the D455 color optical frame (C) into the robot base frame (B): P_B = B_T_C * P_C.',
        'parent_frame': metadata.get('robot_base_frame'),
        'child_frame': metadata.get('color_optical_frame'),
        'translation_xyz_m': list(b_t_c_t),
        'quaternion_xyzw': list(b_t_c_q),
        'matrix_4x4': b_t_c.tolist(),
    }
    data['C_T_B'] = {
        'description': 'Inverse of B_T_C. Transforms a point from the robot base frame (B) into the D455 color optical frame (C): P_C = C_T_B * P_B.',
        'parent_frame': metadata.get('color_optical_frame'),
        'child_frame': metadata.get('robot_base_frame'),
        'translation_xyz_m': list(c_t_b_t),
        'quaternion_xyzw': list(c_t_b_q),
        'matrix_4x4': c_t_b.tolist(),
    }

    yaml_path = os.path.join(output_dir, 'extrinsic_calibration_result.yaml')
    utils.save_yaml(yaml_path, data)

    txt_path = os.path.join(output_dir, 'extrinsic_calibration_report.txt')
    with open(txt_path, 'w') as f:
        f.write(render_text_report(data))

    return yaml_path, txt_path


def render_text_report(data):
    lines = []
    lines.append('Eye-to-hand extrinsic calibration report')
    lines.append('=' * 60)
    lines.append('Calibration date: %s' % data.get('calibration_date'))
    lines.append('Algorithm: %s' % data.get('algorithm'))
    lines.append('Robot base frame (B): %s' % data.get('robot_base_frame'))
    lines.append('Robot moving frame used: %s (%s)' %
                 (data.get('robot_moving_frame'), data.get('robot_moving_frame_id')))
    lines.append('D455 color optical frame (C): %s' % data.get('color_optical_frame'))
    lines.append('Checkerboard frame (G): %s' % data.get('checkerboard_frame'))
    lines.append('Number of calibration samples: %s' % data.get('num_samples'))
    lines.append('Samples excluded: %s' % data.get('samples_excluded'))
    lines.append('')
    lines.append('B_T_C (P_B = B_T_C * P_C):')
    lines.append('  translation (m): %r' % (data['B_T_C']['translation_xyz_m'],))
    lines.append('  quaternion (xyzw): %r' % (data['B_T_C']['quaternion_xyzw'],))
    lines.append('')
    lines.append('C_T_B = inverse(B_T_C) (P_C = C_T_B * P_B):')
    lines.append('  translation (m): %r' % (data['C_T_B']['translation_xyz_m'],))
    lines.append('  quaternion (xyzw): %r' % (data['C_T_B']['quaternion_xyzw'],))
    lines.append('')
    if 'validation' in data:
        v = data['validation']
        lines.append('Holdout validation:')
        lines.append('  verdict: %s' % v.get('verdict'))
        for reason in v.get('reasons', []):
            lines.append('    - %s' % reason)
        lines.append('  translation RMSE (mm): %.3f' % v.get('translation_rmse_mm', float('nan')))
        lines.append('  rotation RMSE (deg): %.3f' % v.get('rotation_rmse_deg', float('nan')))
    if 'repeatability' in data:
        r = data['repeatability']
        lines.append('')
        lines.append('Repeatability vs previous run:')
        lines.append('  translation difference (mm): %.3f' % r.get('translation_difference_mm', float('nan')))
        lines.append('  rotation difference (deg): %.3f' % r.get('rotation_difference_deg', float('nan')))
    return '\n'.join(lines) + '\n'
