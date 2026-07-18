#!/usr/bin/env python2
from __future__ import division, print_function

"""Section 21 repeatability test: compares two independently collected
validation sessions (each produced by validate_intrinsics_node.py) and
reports whether they lead to the same general conclusion.

Usage:
    compare_repeatability.py <session_dir_1> <session_dir_2> [--rmse-tol PX] [--p95-tol PX]

This script is read-only: it only compares two summary.yaml files that were
already written to disk, it never touches the camera or its calibration.
"""

import argparse
import os
import sys

import yaml


def load_summary(session_dir):
    path = os.path.join(session_dir, 'summary.yaml')
    with open(path, 'r') as f:
        return yaml.safe_load(f)


def compare(summary_a, summary_b, rmse_tol, p95_tol):
    lines = []
    ok = True

    def report(label, a, b, tol=None):
        text = '%-32s A=%-12s B=%-12s' % (label, a, b)
        if tol is not None and isinstance(a, (int, float)) and isinstance(b, (int, float)):
            diff = abs(a - b)
            text += '  diff=%.4f (tol=%.4f)%s' % (diff, tol, '' if diff <= tol else '  MISMATCH')
        lines.append(text)

    report('Global RMSE (px)', summary_a['rmse'], summary_b['rmse'], rmse_tol)
    report('Global median error (px)', summary_a['median_error'], summary_b['median_error'], rmse_tol)
    report('Global 95th-percentile (px)', summary_a['p95_error'], summary_b['p95_error'], p95_tol)
    report('Systematic pattern', summary_a['systematic_pattern'], summary_b['systematic_pattern'])
    report('Worst-performing quadrant',
           summary_a['pattern_findings'].get('worst_quadrant'),
           summary_b['pattern_findings'].get('worst_quadrant'))
    report('Final result', summary_a['level'], summary_b['level'])
    report('Recommendation', summary_a['conclusion'], summary_b['conclusion'])

    rmse_close = abs(summary_a['rmse'] - summary_b['rmse']) <= rmse_tol
    p95_close = abs(summary_a['p95_error'] - summary_b['p95_error']) <= p95_tol
    same_level = summary_a['level'] == summary_b['level']
    same_pattern_flag = summary_a['systematic_pattern'] == summary_b['systematic_pattern']

    ok = rmse_close and p95_close and same_level and same_pattern_flag
    return ok, lines


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('session_dir_1')
    parser.add_argument('session_dir_2')
    parser.add_argument('--rmse-tol', type=float, default=0.2,
                         help='Max allowed |RMSE_A - RMSE_B| in pixels to call the two datasets repeatable')
    parser.add_argument('--p95-tol', type=float, default=0.3,
                         help='Max allowed |p95_A - p95_B| in pixels')
    args = parser.parse_args()

    summary_a = load_summary(args.session_dir_1)
    summary_b = load_summary(args.session_dir_2)

    ok, lines = compare(summary_a, summary_b, args.rmse_tol, args.p95_tol)

    print('REPEATABILITY COMPARISON')
    print('=========================')
    print('Session A: %s' % args.session_dir_1)
    print('Session B: %s' % args.session_dir_2)
    print('')
    for line in lines:
        print(line)
    print('')
    print('Repeatability confirmed: %s' % ('YES' if ok else 'NO'))

    sys.exit(0 if ok else 2)


if __name__ == '__main__':
    main()
