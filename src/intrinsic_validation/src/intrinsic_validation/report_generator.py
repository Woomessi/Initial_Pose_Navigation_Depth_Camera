from __future__ import division, print_function

import os

import cv2
import matplotlib
matplotlib.use('Agg')  # noqa: E402  (must precede pyplot import; no GUI needed for PNG output)
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np

from intrinsic_validation import utils


# ---------------------------------------------------------------------------
# Annotated-image drawing
# ---------------------------------------------------------------------------

def draw_reprojection_overlay(image, observed, reprojected):
    """Section 14: observed vs. reprojected corners with distinguishable
    markers and a connecting line between each pair."""
    img = image.copy()
    for (ox, oy), (rx, ry) in zip(observed, reprojected):
        o = (int(round(ox)), int(round(oy)))
        r = (int(round(rx)), int(round(ry)))
        cv2.circle(img, o, 4, (0, 255, 0), 1)
        cv2.drawMarker(img, r, (0, 0, 255), markerType=cv2.MARKER_CROSS,
                        markerSize=8, thickness=1)
        cv2.line(img, o, r, (255, 0, 255), 1)
    cv2.putText(img, 'observed=green circle  reprojected=red cross',
                (10, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    return img


# ---------------------------------------------------------------------------
# Session directory layout
# ---------------------------------------------------------------------------

def create_session_dir(base_dir, timestamp):
    session_dir = os.path.join(base_dir, 'session_%s' % timestamp)
    for sub in ('images/accepted', 'images/rejected', 'images/annotated', 'plots'):
        utils.ensure_dir(os.path.join(session_dir, sub))
    return session_dir


# ---------------------------------------------------------------------------
# Per-frame persistence (section 22 "Per-frame data")
# ---------------------------------------------------------------------------

def save_frame_images(session_dir, record):
    subdir = 'accepted' if record.accepted else 'rejected'
    stem = 'frame_%05d' % record.index
    if record.original_image is not None:
        utils.save_image(
            os.path.join(session_dir, 'images', subdir, stem + '_original.png'),
            record.original_image)
    if record.annotated_image is not None:
        utils.save_image(
            os.path.join(session_dir, 'images', 'annotated', stem + '_annotated.png'),
            record.annotated_image)


def frame_corner_rows(record):
    rows = []
    if record.corners is None:
        return rows
    reproj = record.reprojected_corners
    resid = record.residuals
    norms = record.residual_norms
    for j in range(record.corners.shape[0]):
        row = {
            'frame_index': record.index,
            'corner_index': j,
            'u': record.corners[j, 0],
            'v': record.corners[j, 1],
        }
        if reproj is not None:
            row['u_hat'] = reproj[j, 0]
            row['v_hat'] = reproj[j, 1]
            row['du'] = resid[j, 0]
            row['dv'] = resid[j, 1]
            row['error_px'] = norms[j]
        rows.append(row)
    return rows


def frame_summary_row(record):
    row = {
        'frame_index': record.index,
        'stamp': utils.timestamp_str(record.stamp) if record.stamp is not None else '',
        'accepted': record.accepted,
        'rejection_reason': record.rejection_reason or '',
    }
    row.update(dict((k, v) for k, v in record.quality_metrics.items()
                     if not isinstance(v, (list, tuple, dict))))
    if record.accepted:
        row.update(dict((k, v) for k, v in record.stats.items()
                         if not isinstance(v, (list, tuple, dict))))
    return row


def save_per_frame_data(session_dir, all_records):
    corner_rows = []
    summary_rows = []
    for record in all_records:
        save_frame_images(session_dir, record)
        corner_rows.extend(frame_corner_rows(record))
        summary_rows.append(frame_summary_row(record))

    if corner_rows:
        fieldnames = ['frame_index', 'corner_index', 'u', 'v', 'u_hat', 'v_hat', 'du', 'dv', 'error_px']
        utils.save_csv(os.path.join(session_dir, 'per_corner_residuals.csv'), fieldnames, corner_rows)

    if summary_rows:
        fieldnames = sorted(set(k for row in summary_rows for k in row.keys()))
        # keep a stable, readable column order with the identifying fields first
        head = ['frame_index', 'stamp', 'accepted', 'rejection_reason']
        fieldnames = head + [f for f in fieldnames if f not in head]
        utils.save_csv(os.path.join(session_dir, 'per_frame_summary.csv'), fieldnames, summary_rows)


# ---------------------------------------------------------------------------
# Plots (section 22 "Summary data": coverage image, residual-vector image,
# error histograms)
# ---------------------------------------------------------------------------

def plot_coverage_grid(counts, out_path,
                        title='Dataset coverage (accepted frames per image region)'):
    fig, ax = plt.subplots(figsize=(6, 5))
    im = ax.imshow(counts, cmap='viridis')
    for (r, c), v in np.ndenumerate(counts):
        ax.text(c, r, str(int(v)), ha='center', va='center', color='white')
    ax.set_title(title)
    ax.set_xlabel('column region')
    ax.set_ylabel('row region')
    fig.colorbar(im, ax=ax, label='accepted frame count')
    fig.tight_layout()
    fig.savefig(out_path, dpi=120)
    plt.close(fig)


def plot_residual_vectors(points, residuals, image_size, out_path, vector_scale=30.0):
    pts = np.asarray(points)
    res = np.asarray(residuals)
    w, h = image_size
    fig, ax = plt.subplots(figsize=(8, 6))
    ax.scatter(pts[:, 0], pts[:, 1], s=4, c='tab:blue', alpha=0.4)
    ax.quiver(pts[:, 0], pts[:, 1], res[:, 0], res[:, 1],
              angles='xy', scale_units='xy', scale=1.0 / vector_scale,
              color='tab:red', width=0.0025)
    ax.set_xlim(0, w)
    ax.set_ylim(h, 0)
    ax.set_title('Residual vectors over the image plane (magnified x%.0f)' % vector_scale)
    ax.set_xlabel('u (px)')
    ax.set_ylabel('v (px)')
    fig.tight_layout()
    fig.savefig(out_path, dpi=120)
    plt.close(fig)


def plot_error_histogram(norms, out_path):
    norms = np.asarray(norms)
    fig, ax = plt.subplots(figsize=(6, 4))
    ax.hist(norms, bins=30, color='tab:blue', edgecolor='black')
    ax.axvline(float(np.mean(norms)), color='tab:orange', label='mean')
    ax.axvline(float(np.median(norms)), color='tab:green', label='median')
    ax.set_xlabel('reprojection error (px)')
    ax.set_ylabel('corner count')
    ax.set_title('Global reprojection error distribution')
    ax.legend()
    fig.tight_layout()
    fig.savefig(out_path, dpi=120)
    plt.close(fig)


def plot_combined_corners(all_points, image_size, out_path):
    pts = np.asarray(all_points)
    w, h = image_size
    fig, ax = plt.subplots(figsize=(8, 6))
    ax.scatter(pts[:, 0], pts[:, 1], s=3, c='tab:blue', alpha=0.3)
    ax.set_xlim(0, w)
    ax.set_ylim(h, 0)
    ax.set_title('All detected corner positions (accepted frames)')
    ax.set_xlabel('u (px)')
    ax.set_ylabel('v (px)')
    fig.tight_layout()
    fig.savefig(out_path, dpi=120)
    plt.close(fig)


def plot_rmse_ranking(per_image_stats_list, out_path):
    indices = [s['frame_index'] for s in per_image_stats_list]
    rmses = [s['rmse_px'] for s in per_image_stats_list]
    order = np.argsort(rmses)
    fig, ax = plt.subplots(figsize=(8, 4))
    ax.bar(range(len(order)), [rmses[i] for i in order], color='tab:blue')
    ax.set_xticks(range(len(order)))
    ax.set_xticklabels([str(indices[i]) for i in order], rotation=90, fontsize=6)
    ax.set_xlabel('frame index (sorted by RMSE)')
    ax.set_ylabel('per-image RMSE (px)')
    ax.set_title('Per-image RMSE ranking')
    fig.tight_layout()
    fig.savefig(out_path, dpi=120)
    plt.close(fig)


# ---------------------------------------------------------------------------
# Final human-readable report (sections 25 & 26)
# ---------------------------------------------------------------------------

_REPORT_TEMPLATE = """\
INTRINSIC PARAMETER VALIDATION REPORT
======================================
Camera: Intel RealSense D455
Stream: color
ROS image topic: %(image_topic)s
ROS camera information topic: %(info_topic)s
Resolution: %(width)dx%(height)d
Checkerboard: %(corners_x)d x %(corners_y)d inner corners, %(square_size_mm).2f mm squares
Session: %(session_dir)s
Repeatability confirmed: %(repeatability)s

DATASET
-------
Accepted images: %(num_accepted)d
Rejected images: %(num_rejected)d
Rejection reasons: %(rejection_counts)s
Coverage issues: %(coverage_issues)s

GLOBAL REPROJECTION ERROR
--------------------------
Global mean reprojection error: %(mean_error).4f px
Global median reprojection error: %(median_error).4f px
Global RMSE: %(rmse).4f px
Global 95th-percentile error: %(p95_error).4f px
Maximum error: %(max_error).4f px
Centre-region RMSE: %(centre_rmse)s px
Edge-region RMSE: %(edge_rmse)s px

RESIDUAL PATTERN
-----------------
Systematic residual pattern: %(systematic_pattern)s
Details: %(pattern_details)s

INDEPENDENT CALIBRATION COMPARISON
------------------------------------
%(independent_summary)s

FINAL DECISION LOGIC (section 25)
-----------------------------------
1. Which image stream was validated? color (%(image_topic)s)
2. Which intrinsic parameters were tested? factory K/D from %(info_topic)s
3. Which resolution was used? %(width)dx%(height)d
4. How many images were accepted? %(num_accepted)d
5. Was the full field of view adequately covered? %(fov_covered)s
6. What was the global RMSE? %(rmse).4f px
7. What was the 95th-percentile error? %(p95_error).4f px
8. Were systematic residual patterns observed? %(systematic_pattern)s
9. Were edge errors significantly worse than centre errors? %(edge_worse)s
10. Did an independently estimated model improve holdout performance? %(holdout_improved)s
11. Were the results repeatable? %(repeatability)s
12. Should the factory parameters be retained? %(retain_recommendation)s

FINAL RESULT
------------
Result: %(level)s
Conclusion: %(conclusion)s
Recommendation: %(recommendation)s

Reasons:
%(reasons_bulleted)s

No factory calibration parameters were written or modified by this program.
"""


def save_session_metadata(session_dir, session_info, config, camera_info_dict):
    """Section 22 'Session information' + 'Camera parameters'."""
    utils.save_yaml(os.path.join(session_dir, 'session_info.yaml'), session_info)
    utils.save_yaml(os.path.join(session_dir, 'config_used.yaml'), config.as_dict())
    utils.save_yaml(os.path.join(session_dir, 'camera_info.yaml'), camera_info_dict)


def save_summary(session_dir, summary):
    utils.save_yaml(os.path.join(session_dir, 'summary.yaml'), summary)
    utils.save_json(os.path.join(session_dir, 'summary.json'), summary)
    with open(os.path.join(session_dir, 'final_report.txt'), 'w') as f:
        f.write(build_report_text(summary))


def build_report_text(summary):
    s = dict(summary)
    s['rejection_counts'] = ', '.join('%s=%d' % (k, v) for k, v in sorted(
        summary['rejection_counts'].items())) or 'none'
    s['coverage_issues'] = '; '.join(summary['coverage_issues']) or 'none'
    s['centre_rmse'] = ('%.4f' % summary['centre_rmse_px']) if summary['centre_rmse_px'] is not None else 'n/a'
    s['edge_rmse'] = ('%.4f' % summary['edge_rmse_px']) if summary['edge_rmse_px'] is not None else 'n/a'
    s['systematic_pattern'] = 'yes' if summary['systematic_pattern'] else 'no'
    s['pattern_details'] = summary['pattern_details'] or 'none flagged'
    s['fov_covered'] = 'yes' if not summary['coverage_issues'] else 'no (see coverage issues above)'
    s['edge_worse'] = 'yes' if summary.get('edge_worse') else 'no'
    s['holdout_improved'] = summary.get('holdout_improved_text', 'not evaluated')
    s['repeatability'] = {True: 'yes', False: 'no', None: 'not evaluated in this session'}[
        summary['repeatability_ok']]
    s['retain_recommendation'] = summary['retain_recommendation']
    s['reasons_bulleted'] = '\n'.join('  - %s' % r for r in summary['reasons'])
    s['independent_summary'] = summary['independent_summary']
    return _REPORT_TEMPLATE % s
