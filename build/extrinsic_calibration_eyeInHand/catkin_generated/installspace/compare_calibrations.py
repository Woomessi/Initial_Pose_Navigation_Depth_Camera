#!/usr/bin/env python2
from __future__ import division, print_function

"""Sections 28-29: compares two independently saved H_T_C results.

Use this both for:
  * Repeatability (section 28): two runs using the SAME robot hand frame,
    restarted nodes, different pose order.
  * End-effector vs tooltip diagnostic (section 29): two runs using
    DIFFERENT robot hand frames but the same camera/board mounting. Note
    that unlike the eye-to-hand case, the two H_T_C results here are
    calibrations relative to two DIFFERENT frames (E and T), so a raw
    numeric comparison is only a rough sanity check; a proper comparison
    composes each result with the verified E_T_T (section 5) first. This
    script performs the raw comparison and prints a reminder about that
    caveat when the moving frames differ.

Usage:
    compare_calibrations.py <calibration_A.yaml> <calibration_B.yaml> \
        [--translation-tol-mm MM] [--rotation-tol-deg DEG]

This script only reads already-saved YAML files; it never touches ROS.
"""

import argparse
import sys

import numpy as np
import yaml

from extrinsic_calibration_eyeInHand.transforms import relative_transform_error


def load_calibration(path):
    with open(path, 'r') as f:
        return yaml.safe_load(f)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('calibration_a')
    parser.add_argument('calibration_b')
    parser.add_argument('--translation-tol-mm', type=float, default=5.0,
                         help='Max allowed camera-translation difference (section 28 default: 3-5 mm)')
    parser.add_argument('--rotation-tol-deg', type=float, default=1.0,
                         help='Max allowed camera-rotation difference (section 28 default: 0.5-1.0 deg)')
    args = parser.parse_args()

    calib_a = load_calibration(args.calibration_a)
    calib_b = load_calibration(args.calibration_b)

    h_t_c_a = np.asarray(calib_a['H_T_C']['matrix_4x4'], dtype=np.float64)
    h_t_c_b = np.asarray(calib_b['H_T_C']['matrix_4x4'], dtype=np.float64)

    t_err, r_err = relative_transform_error(h_t_c_a, h_t_c_b)

    print('CALIBRATION COMPARISON')
    print('=======================')
    print('A: %s (moving frame: %s)' % (args.calibration_a, calib_a.get('robot_moving_frame')))
    print('B: %s (moving frame: %s)' % (args.calibration_b, calib_b.get('robot_moving_frame')))
    print('')
    print('Camera translation difference: %.3f mm (tol %.1f mm)' % (t_err * 1000.0, args.translation_tol_mm))
    print('Camera rotation difference:    %.4f deg (tol %.1f deg)' % (r_err, args.rotation_tol_deg))

    ok = (t_err * 1000.0) <= args.translation_tol_mm and r_err <= args.rotation_tol_deg

    for label, calib in (('A', calib_a), ('B', calib_b)):
        v = calib.get('validation')
        if v:
            print('')
            print('%s holdout validation: verdict=%s translation_rmse=%.3f mm rotation_rmse=%.4f deg' % (
                label, v.get('verdict'), v.get('translation_rmse_mm', float('nan')),
                v.get('rotation_rmse_deg', float('nan'))))

    if calib_a.get('robot_moving_frame') != calib_b.get('robot_moving_frame'):
        print('')
        print('NOTE: these two calibrations used DIFFERENT robot hand frames '
              '(section 29 diagnostic). H_T_C_A and H_T_C_B are transforms relative to '
              'DIFFERENT parent frames (E vs T), so the raw difference above is only a '
              'rough sanity check -- compose each with the verified E_T_T (section 5) '
              'before drawing conclusions. A large disagreement after that composition '
              'suggests: incorrect interpretation of one pose topic, a non-constant '
              'end-effector-to-tooltip transform, timestamp/quaternion/unit problems, or '
              'transformation-direction errors -- investigate before trusting either result.')

    print('')
    print('Within tolerance: %s' % ('YES' if ok else 'NO'))
    sys.exit(0 if ok else 2)


if __name__ == '__main__':
    main()
