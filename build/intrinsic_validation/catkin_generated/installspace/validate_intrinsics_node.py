#!/usr/bin/env python2
from __future__ import division, print_function

import os
import sys

import cv2
import numpy as np
import rospy

from intrinsic_validation import (
    acceptance,
    checkerboard_detector,
    checkerboard_model,
    config as config_mod,
    dataset_manager,
    global_analysis,
    image_quality,
    independent_calibration,
    pose_reprojection,
    report_generator,
    ros_input,
    utils,
)


WINDOW_NAME = 'Intrinsic Validation - D455 color'
ORDERING_WINDOW = 'Ordering check - press any key to confirm'
UNDISTORT_WINDOW = 'Original (left) vs undistorted (right) - press any key'


def _fmt(value):
    return '%.4f' % value if value is not None else 'n/a'


def _get_param(name, default):
    try:
        return rospy.get_param(name, default)
    except Exception:
        return default


class ValidationNode(object):
    """Orchestrates the read-only D455 color-intrinsics validation pipeline
    described in intrinsic_val.txt. This class only wires the components
    from section 23 together; all of the actual math lives in the
    intrinsic_validation package modules."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.input = ros_input.RosInputHandler(
            cfg['ros']['color_image_topic'], cfg['ros']['color_info_topic'])
        self.quality = image_quality.ImageQualityEvaluator(
            cfg['image_quality']['blur_laplacian_var_min'],
            cfg['image_quality']['underexposed_mean_max'],
            cfg['image_quality']['overexposed_mean_min'],
            cfg['image_quality']['saturated_pixel_fraction_max'])
        self.object_points = checkerboard_model.build_object_points(
            cfg['checkerboard']['inner_corners_x'],
            cfg['checkerboard']['inner_corners_y'],
            cfg['checkerboard']['square_size_m'])

        self.detector = None
        self.dataset = None
        self.factory_camera_info = None
        self.factory_K = None
        self.factory_D = None
        self.initial_resolution = None
        self.terminated_due_to_resolution_change = False
        self.last_message = 'none yet'

    # ------------------------------------------------------------------
    # Setup
    # ------------------------------------------------------------------

    def wait_for_ready(self):
        rospy.loginfo('Waiting for %s and %s ...', self.input.image_topic, self.input.info_topic)
        if not self.input.wait_for_data(timeout=30.0):
            rospy.logerr('Timed out waiting for the color image/camera_info topics. '
                          'Is the RealSense driver running (roslaunch realsense2_camera rs_camera.launch)?')
            return False

        camera_info = self.input.get_first_camera_info()
        snapshot, _ = self.input.get_latest()
        issues = ros_input.check_frame_consistency(snapshot, camera_info)
        for issue in issues:
            rospy.logwarn('CameraInfo consistency issue: %s', issue)

        # The factory intrinsics are frozen for the whole session (section 5):
        # everything downstream projects against this single K/D, never a
        # later CameraInfo message.
        self.factory_camera_info = camera_info
        self.factory_K = ros_input.camera_matrix_from_info(camera_info)
        self.factory_D = ros_input.dist_coeffs_from_info(camera_info)
        self.initial_resolution = (camera_info.width, camera_info.height)

        self.detector = checkerboard_detector.CheckerboardDetector(
            self.cfg['checkerboard']['inner_corners_x'],
            self.cfg['checkerboard']['inner_corners_y'],
            self.cfg['checkerboard']['min_board_coverage_fraction'],
            self.cfg['checkerboard']['min_corner_margin_px'])

        self.dataset = dataset_manager.DatasetManager(
            self.cfg['acquisition']['min_translation_diff_m'],
            self.cfg['acquisition']['min_rotation_diff_deg'],
            self.cfg['coverage_grid']['cols'],
            self.cfg['coverage_grid']['rows'],
            self.initial_resolution)

        rospy.loginfo('Factory CameraInfo received: %dx%d, distortion_model=%s',
                       camera_info.width, camera_info.height, camera_info.distortion_model)
        return True

    # ------------------------------------------------------------------
    # Manual acquisition loop (section 9)
    # ------------------------------------------------------------------

    def run_interactive(self):
        cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
        rate = rospy.Rate(15)
        rospy.loginfo('Manual capture mode. Keys: SPACE/c=capture  o=ordering-check  '
                       'u=undistort preview  q/ESC=finish and generate report')

        while not rospy.is_shutdown():
            snapshot, camera_info = self.input.get_latest()
            if snapshot is None:
                rate.sleep()
                continue

            if (snapshot.width, snapshot.height) != self.initial_resolution:
                rospy.logerr(
                    'Image resolution changed from %s to %s mid-session; terminating '
                    'per section 5. Start a new validation session.',
                    self.initial_resolution, (snapshot.width, snapshot.height))
                self.terminated_due_to_resolution_change = True
                break

            detection = self.detector.detect(snapshot.image)
            display = self._build_live_display(snapshot.image, detection)
            cv2.imshow(WINDOW_NAME, display)
            key = cv2.waitKey(1) & 0xFF

            if key in (ord('q'), 27):
                break
            elif key in (ord('c'), 32):
                self._handle_capture_request(snapshot, detection)
            elif key == ord('o') and detection.found:
                self._show_ordering_check(snapshot.image, detection.corners)
            elif key == ord('u'):
                self._show_undistort_preview(snapshot.image)

            if self.dataset.num_accepted() >= self.cfg['acquisition']['max_accepted_images']:
                rospy.loginfo('Reached the configured maximum of %d accepted images.',
                               self.cfg['acquisition']['max_accepted_images'])
                break

            rate.sleep()

        cv2.destroyAllWindows()

    def _build_live_display(self, image, detection):
        display = image.copy()
        if detection.found:
            display = self.detector.draw_corners(display, detection.corners)

        lines = ['resolution: %dx%d' % (image.shape[1], image.shape[0]),
                 'pattern detected: %s' % ('YES' if detection.found else 'no')]

        if detection.found:
            lines.append('coverage: %.1f%% (min %.1f%%)  margin ok: %s' % (
                detection.coverage_fraction * 100,
                self.cfg['checkerboard']['min_board_coverage_fraction'] * 100,
                detection.margin_ok))
            gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
            qm = self.quality.evaluate(gray, detection.corners)
            bits = []
            if qm['blurred']:
                bits.append('BLURRED')
            if qm['underexposed']:
                bits.append('UNDEREXPOSED')
            if qm['overexposed']:
                bits.append('OVEREXPOSED')
            lines.append('quality: %s' % (', '.join(bits) if bits else 'ok'))
        else:
            lines.append('cannot capture: %s' % detection.reason)

        lines.append('accepted: %d   rejected: %d' % (
            self.dataset.num_accepted(), self.dataset.num_rejected()))
        lines.append('last capture: %s' % self.last_message)

        y = 20
        for line in lines:
            cv2.putText(display, line, (10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 255, 0), 1, cv2.LINE_AA)
            y += 18
        return display

    def _set_message(self, message):
        self.last_message = message
        rospy.loginfo(message)

    def _handle_capture_request(self, snapshot, detection):
        """Implements section 9's ordered checks: detect -> full pattern ->
        subpixel (already done by the detector) -> quality -> pose novelty
        -> save only if everything passes."""
        record = self.dataset.new_record(snapshot.header.stamp)
        record.original_image = snapshot.image

        if not detection.found:
            self.dataset.add_rejected(record, detection.reason)
            self._set_message('rejected (%s)' % detection.reason)
            return

        record.corners = detection.corners
        record.coverage_fraction = detection.coverage_fraction
        record.centre_px = tuple(detection.centre)

        if not detection.margin_ok:
            self.dataset.add_rejected(record, 'corner_too_close_to_boundary')
            self._set_message('rejected (a corner is too close to the image boundary)')
            return
        if not detection.coverage_ok:
            self.dataset.add_rejected(record, 'insufficient_board_coverage')
            self._set_message('rejected (board coverage %.1f%% below minimum)' %
                               (detection.coverage_fraction * 100))
            return

        gray = cv2.cvtColor(snapshot.image, cv2.COLOR_BGR2GRAY)
        qm = self.quality.evaluate(gray, detection.corners)
        record.quality_metrics = qm
        if qm['blurred']:
            self.dataset.add_rejected(record, 'motion_blur')
            self._set_message('rejected (motion blur, Laplacian variance=%.1f)' % qm['blur_variance'])
            return
        if qm['underexposed']:
            self.dataset.add_rejected(record, 'underexposed')
            self._set_message('rejected (underexposed)')
            return
        if qm['overexposed']:
            self.dataset.add_rejected(record, 'overexposed')
            self._set_message('rejected (overexposed)')
            return

        pose = pose_reprojection.estimate_pose(
            self.object_points, detection.corners, self.factory_K, self.factory_D)
        if not pose.success:
            self.dataset.add_rejected(record, pose.reason)
            self._set_message('rejected (pose estimation failed: %s)' % pose.reason)
            return

        if not self.dataset.is_pose_novel(pose.rvec, pose.tvec):
            self.dataset.add_rejected(record, 'pose_too_similar_to_recent')
            self._set_message('rejected (pose too similar to a recently accepted frame)')
            return

        reproj = pose_reprojection.reproject_corners(
            self.object_points, pose.rvec, pose.tvec, self.factory_K, self.factory_D)
        residuals, norms = pose_reprojection.compute_residuals(detection.corners, reproj)
        stats = pose_reprojection.per_image_statistics(
            residuals, norms, detection.corners, pose.rvec, pose.tvec, detection.coverage_fraction)

        if stats['rmse_px'] > self.cfg['image_quality']['max_sane_rmse_px']:
            self.dataset.add_rejected(record, 'unstable_pnp_pose')
            self._set_message('rejected (RMSE %.1f px indicates an unstable pose/correspondence '
                               'error)' % stats['rmse_px'])
            return

        record.rvec = pose.rvec
        record.tvec = pose.tvec
        record.reprojected_corners = reproj
        record.residuals = residuals
        record.residual_norms = norms
        record.stats = stats
        record.annotated_image = report_generator.draw_reprojection_overlay(
            snapshot.image, detection.corners, reproj)

        self.dataset.add_accepted(record)
        self._set_message('ACCEPTED frame %d (RMSE=%.3f px, coverage=%.1f%%)' %
                           (record.index, stats['rmse_px'], detection.coverage_fraction * 100))

    def _show_ordering_check(self, image, corners):
        debug_img = checkerboard_model.draw_ordering_debug(image, corners, self.detector.pattern_size)
        cv2.imshow(ORDERING_WINDOW, debug_img)
        cv2.waitKey(0)
        cv2.destroyWindow(ORDERING_WINDOW)

    def _show_undistort_preview(self, image):
        """Section 18: optional, qualitative only -- never used to accept or
        reject a frame."""
        undistorted = cv2.undistort(image, self.factory_K, self.factory_D)
        side_by_side = np.hstack([image, undistorted])
        cv2.imshow(UNDISTORT_WINDOW, side_by_side)
        cv2.waitKey(0)
        cv2.destroyWindow(UNDISTORT_WINDOW)

    # ------------------------------------------------------------------
    # Post-acquisition analysis and report (sections 12/15-20/22/25/26)
    # ------------------------------------------------------------------

    def finalize_session(self):
        accepted = self.dataset.accepted
        if not accepted:
            rospy.logerr('No accepted frames; nothing to analyse or save.')
            return

        image_size = self.initial_resolution
        grid_shape = (self.cfg['coverage_grid']['rows'], self.cfg['coverage_grid']['cols'])

        all_points = np.concatenate([r.corners for r in accepted], axis=0)
        all_residuals = np.concatenate([r.residuals for r in accepted], axis=0)
        all_norms = np.concatenate([r.residual_norms for r in accepted], axis=0)

        global_stats = global_analysis.global_error_metrics(
            all_norms, all_residuals[:, 0], all_residuals[:, 1])

        regional_stats = global_analysis.group_statistics(
            accepted, lambda r: global_analysis.region_key(r, image_size, grid_shape))
        distance_stats = global_analysis.group_statistics(
            accepted, lambda r: global_analysis.distance_key(r, self.cfg['distance_buckets_m']))
        tilt_stats = global_analysis.group_statistics(
            accepted, lambda r: global_analysis.tilt_key(r, self.cfg['tilt_buckets_deg']))
        size_stats = global_analysis.group_statistics(
            accepted, lambda r: global_analysis.board_size_key(r, self.cfg['board_size_buckets_fraction']))
        sequence_stats = global_analysis.group_statistics(accepted, global_analysis.sequence_key)

        coverage_issues, coverage_counts = global_analysis.coverage_completeness(self.dataset, accepted)

        principal_point = (self.factory_K[0, 2], self.factory_K[1, 2])
        pattern_findings = global_analysis.residual_pattern_analysis(
            all_points, all_residuals, image_size, principal_point)

        independent_result = independent_calibration.run(
            accepted, self.object_points, self.factory_K, self.factory_D, image_size, self.cfg)

        per_image_stats_list = []
        for r in accepted:
            s = dict(r.stats)
            s['frame_index'] = r.index
            per_image_stats_list.append(s)

        level, reasons, extra = acceptance.classify_result(
            len(accepted), global_stats, per_image_stats_list, regional_stats,
            coverage_issues, pattern_findings, independent_result,
            repeatability_ok=None, config=self.cfg)

        self._save_everything(
            global_stats, regional_stats, distance_stats, tilt_stats, size_stats,
            sequence_stats, coverage_issues, coverage_counts, pattern_findings,
            independent_result, per_image_stats_list, level, reasons, extra, image_size)

    def _save_everything(self, global_stats, regional_stats, distance_stats, tilt_stats,
                          size_stats, sequence_stats, coverage_issues, coverage_counts,
                          pattern_findings, independent_result, per_image_stats_list,
                          level, reasons, extra, image_size):
        timestamp = utils.session_timestamp()
        session_dir = report_generator.create_session_dir(self.cfg.output_base_directory, timestamp)

        session_info = {
            'timestamp': timestamp,
            'image_resolution': {'width': image_size[0], 'height': image_size[1]},
            'color_frame_rate': _get_param('~color_fps', 'unknown'),
            'checkerboard': self.cfg['checkerboard'],
            'ros_distro': os.environ.get('ROS_DISTRO', 'unknown'),
            'opencv_version': cv2.__version__,
            'camera_serial_number': _get_param('~camera_serial_number', 'unknown'),
            'realsense_firmware_version': _get_param('~firmware_version', 'unknown'),
            'realsense_ros_wrapper_version': _get_param('~wrapper_version', 'unknown'),
        }

        camera_info_dict = ros_input.camera_info_to_dict(self.factory_camera_info)
        report_generator.save_session_metadata(session_dir, session_info, self.cfg, camera_info_dict)

        all_records = self.dataset.accepted + self.dataset.rejected
        report_generator.save_per_frame_data(session_dir, all_records)

        plots_dir = os.path.join(session_dir, 'plots')
        report_generator.plot_coverage_grid(coverage_counts, os.path.join(plots_dir, 'coverage_grid.png'))

        accepted = self.dataset.accepted
        all_points = np.concatenate([r.corners for r in accepted], axis=0)
        all_residuals = np.concatenate([r.residuals for r in accepted], axis=0)
        all_norms = np.concatenate([r.residual_norms for r in accepted], axis=0)
        report_generator.plot_residual_vectors(
            all_points, all_residuals, image_size, os.path.join(plots_dir, 'residual_vectors.png'))
        report_generator.plot_error_histogram(all_norms, os.path.join(plots_dir, 'error_histogram.png'))
        report_generator.plot_combined_corners(
            all_points, image_size, os.path.join(plots_dir, 'combined_corners.png'))
        report_generator.plot_rmse_ranking(
            per_image_stats_list, os.path.join(plots_dir, 'rmse_ranking.png'))

        ranked = sorted(per_image_stats_list, key=lambda s: s['rmse_px'])
        best5 = [s['frame_index'] for s in ranked[:5]]
        worst5 = [s['frame_index'] for s in ranked[-5:]]

        rec_title, rec_text = acceptance.recommendation_for_level(level)

        pattern_detail_bits = [
            key.replace('_detected', '') for key in (
                'radial_pattern_detected', 'tangential_pattern_detected',
                'horizontal_bias_detected', 'vertical_bias_detected',
                'quadrant_bias_detected', 'boundary_growth_detected')
            if pattern_findings.get(key)]

        ic_cfg = self.cfg['independent_calibration']
        if independent_result is None:
            independent_summary = ('Not run (fewer than %d accepted images, so a candidate '
                                    'model would not be meaningful).' % ic_cfg['min_images_required'])
            holdout_improved_text = 'not evaluated'
        else:
            independent_summary = (
                'fx diff: %s%%  fy diff: %s%%  cx diff: %s px  cy diff: %s px | '
                'Factory holdout RMSE: %s px  Candidate holdout RMSE: %s px  '
                'Improvement: %s%%' % (
                    _fmt(independent_result.fx_diff_pct), _fmt(independent_result.fy_diff_pct),
                    _fmt(independent_result.cx_diff_px), _fmt(independent_result.cy_diff_px),
                    _fmt(independent_result.factory_holdout_rmse),
                    _fmt(independent_result.candidate_holdout_rmse),
                    _fmt(independent_result.holdout_improvement_pct)))
            improvement = independent_result.holdout_improvement_pct
            if improvement is None:
                holdout_improved_text = 'inconclusive'
            elif improvement > ic_cfg['holdout_improvement_significant_pct']:
                holdout_improved_text = 'yes, significantly'
            elif improvement > ic_cfg['holdout_improvement_small_pct']:
                holdout_improved_text = 'slightly'
            else:
                holdout_improved_text = 'no'

        edge_worse = bool(extra['centre_rmse_px'] is not None and extra['edge_rmse_px'] is not None and
                           extra['edge_rmse_px'] > extra['centre_rmse_px'])

        summary = {
            'image_topic': self.input.image_topic,
            'info_topic': self.input.info_topic,
            'width': image_size[0],
            'height': image_size[1],
            'corners_x': self.cfg['checkerboard']['inner_corners_x'],
            'corners_y': self.cfg['checkerboard']['inner_corners_y'],
            'square_size_mm': self.cfg['checkerboard']['square_size_m'] * 1000.0,
            'session_dir': session_dir,
            'num_accepted': len(accepted),
            'num_rejected': self.dataset.num_rejected(),
            'rejection_counts': self.dataset.rejection_counts(),
            'coverage_issues': coverage_issues,
            'mean_error': global_stats['mean_error_px'],
            'median_error': global_stats['median_error_px'],
            'rmse': global_stats['rmse_px'],
            'p95_error': global_stats['p95_error_px'],
            'max_error': global_stats['max_error_px'],
            'centre_rmse_px': extra['centre_rmse_px'],
            'edge_rmse_px': extra['edge_rmse_px'],
            'edge_worse': edge_worse,
            'systematic_pattern': bool(
                pattern_findings.get('radial_pattern_detected') or
                pattern_findings.get('tangential_pattern_detected') or
                pattern_findings.get('quadrant_bias_detected') or
                pattern_findings.get('boundary_growth_detected')),
            'pattern_details': ', '.join(pattern_detail_bits),
            'pattern_findings': pattern_findings,
            'independent_summary': independent_summary,
            'holdout_improved_text': holdout_improved_text,
            'repeatability_ok': None,
            'level': level,
            'conclusion': rec_title,
            'recommendation': rec_text,
            'retain_recommendation': rec_title,
            'reasons': reasons,
            'regional_stats': regional_stats,
            'distance_stats': distance_stats,
            'tilt_stats': tilt_stats,
            'size_stats': size_stats,
            'sequence_stats': sequence_stats,
            'best_5_frames': best5,
            'worst_5_frames': worst5,
            'per_image_stats': per_image_stats_list,
        }

        report_generator.save_summary(session_dir, summary)

        rospy.loginfo('Session saved to %s', session_dir)
        rospy.loginfo('FINAL RESULT: %s -- %s', level, rec_title)
        for reason in reasons:
            rospy.loginfo('  - %s', reason)


def main():
    rospy.init_node('intrinsic_validation_node', anonymous=False)

    config_path = rospy.get_param('~config_file', '')
    if config_path:
        cfg = config_mod.Config.from_yaml_file(os.path.expanduser(config_path))
    else:
        cfg = config_mod.Config.from_ros_params('~config')

    node = ValidationNode(cfg)
    if not node.wait_for_ready():
        sys.exit(1)

    node.run_interactive()

    if node.terminated_due_to_resolution_change:
        sys.exit(1)

    node.finalize_session()


if __name__ == '__main__':
    main()
