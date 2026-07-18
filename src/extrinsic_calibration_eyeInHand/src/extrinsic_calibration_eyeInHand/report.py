from __future__ import division, print_function

"""Section 26: Pass/Warning/Fail engineering acceptance criteria, and
section 30: saving the final calibration result with an unambiguous
labeling of the transform direction.

Unlike the eye-to-hand package, the saved result here is H_T_C -- the pose
of the D455 color optical frame (C) in the robot's selected HAND frame (H,
either the calibration end-effector or calibration tooltip frame), not in
the robot base frame. Section 30 is explicit that this direction must be
labeled unambiguously precisely because it is easy to carry over eye-to-
hand naming (B_T_C) by habit and silently mislabel the parent frame.
"""

import datetime
import os

from extrinsic_calibration_eyeInHand import utils
from extrinsic_calibration_eyeInHand.transforms import decompose, invert


def classify_calibration(metrics, config):
    """`metrics` must contain:
        num_calibration_samples, num_holdout_samples,
        calibration_reprojection_rmse_px (mean over accepted samples),
        holdout_translation_rmse_mm, holdout_rotation_rmse_deg

    Returns (verdict, reasons) where verdict is 'Pass' / 'Warning' / 'Fail'
    and reasons is a list of human-readable strings explaining the verdict.
    The thresholds are numerically identical to the eye-to-hand package's:
    they describe a robot-repeatability / vision-quality budget that does
    not depend on which frame is being held constant (section 26).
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


def save_calibration_result(output_dir, h_t_c, metadata):
    """Section 30: saves H_T_C (and its inverse C_T_H) with an unambiguous
    label of each direction, plus every piece of provenance metadata.
    Never call both directions 'camera extrinsic' without qualification,
    and never reuse the eye-to-hand package's 'B_T_C' key here -- the
    parent frame of this result is the robot HAND frame, not the base.
    """
    utils.ensure_dir(output_dir)
    c_t_h = invert(h_t_c)

    h_t_c_t, h_t_c_q = decompose(h_t_c)
    c_t_h_t, c_t_h_q = decompose(c_t_h)

    data = dict(metadata)
    data['calibration_date'] = datetime.datetime.now().isoformat()
    data['H_T_C'] = {
        'description': (
            'Transforms a point from the D455 color optical frame (C) into the robot '
            'hand frame (H = the selected end-effector or tooltip frame): '
            'P_H = H_T_C * P_C. This is a STATIC transform (section 31): the D455 is '
            'rigidly mounted on the hand frame H, so unlike the eye-to-hand package this '
            'is NOT the robot-base-to-camera transform.'),
        'parent_frame': metadata.get('hand_frame'),
        'child_frame': metadata.get('color_optical_frame'),
        'translation_xyz_m': list(h_t_c_t),
        'quaternion_xyzw': list(h_t_c_q),
        'matrix_4x4': h_t_c.tolist(),
    }
    data['C_T_H'] = {
        'description': 'Inverse of H_T_C. Transforms a point from the robot hand frame (H) into the D455 color optical frame (C): P_C = C_T_H * P_H.',
        'parent_frame': metadata.get('color_optical_frame'),
        'child_frame': metadata.get('hand_frame'),
        'translation_xyz_m': list(c_t_h_t),
        'quaternion_xyzw': list(c_t_h_q),
        'matrix_4x4': c_t_h.tolist(),
    }

    yaml_path = os.path.join(output_dir, 'extrinsic_calibration_eye_in_hand_result.yaml')
    utils.save_yaml(yaml_path, data)

    txt_path = os.path.join(output_dir, 'extrinsic_calibration_eye_in_hand_report.txt')
    with open(txt_path, 'w') as f:
        f.write(render_text_report(data))

    return yaml_path, txt_path


def render_text_report(data):
    lines = []
    lines.append('Eye-in-hand extrinsic calibration report')
    lines.append('=' * 60)
    lines.append('Calibration date: %s' % data.get('calibration_date'))
    lines.append('Algorithm: %s' % data.get('algorithm'))
    lines.append('Robot base frame (B): %s' % data.get('robot_base_frame'))
    lines.append('Robot hand frame used (H): %s (%s)' %
                 (data.get('robot_moving_frame'), data.get('hand_frame')))
    lines.append('D455 color optical frame (C): %s -- rigidly mounted on H, moves with the robot' %
                 data.get('color_optical_frame'))
    lines.append('Checkerboard frame (G): %s -- rigidly mounted on a FIXED external stand' %
                 data.get('checkerboard_frame'))
    lines.append('Number of calibration samples: %s' % data.get('num_samples'))
    lines.append('Samples excluded: %s' % data.get('samples_excluded'))
    lines.append('')
    lines.append('H_T_C (P_H = H_T_C * P_C) -- STATIC, publish as H -> C (section 31):')
    lines.append('  translation (m): %r' % (data['H_T_C']['translation_xyz_m'],))
    lines.append('  quaternion (xyzw): %r' % (data['H_T_C']['quaternion_xyzw'],))
    lines.append('')
    lines.append('C_T_H = inverse(H_T_C) (P_C = C_T_H * P_H):')
    lines.append('  translation (m): %r' % (data['C_T_H']['translation_xyz_m'],))
    lines.append('  quaternion (xyzw): %r' % (data['C_T_H']['quaternion_xyzw'],))
    lines.append('')
    if 'validation' in data:
        v = data['validation']
        lines.append('Holdout validation (checkerboard world-consistency, section 23):')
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
