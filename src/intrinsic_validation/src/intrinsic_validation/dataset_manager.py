from __future__ import division, print_function

import math

import cv2
import numpy as np


class FrameRecord(object):
    """Everything preserved for one candidate frame (section 22)."""

    def __init__(self, index, stamp):
        self.index = index
        self.stamp = stamp
        self.accepted = False
        self.rejection_reason = None

        self.original_image = None
        self.annotated_image = None
        self.corners = None            # Nx2 float64 subpixel detected corners
        self.reprojected_corners = None
        self.residuals = None          # Nx2 (du, dv)
        self.residual_norms = None     # N
        self.rvec = None
        self.tvec = None
        self.quality_metrics = {}
        self.coverage_fraction = None
        self.centre_px = None
        self.stats = {}                # per-image statistics (section 15)


class DatasetManager(object):
    """The dataset manager component (section 23): tracks accepted and
    rejected frames, enforces pose diversity between saved frames (section
    9, step 5), and reports image-region coverage counts for the dataset
    completeness check (section 12)."""

    def __init__(self, min_translation_diff_m, min_rotation_diff_deg,
                 coverage_grid_cols, coverage_grid_rows, image_size):
        self.min_translation_diff_m = min_translation_diff_m
        self.min_rotation_diff_rad = math.radians(min_rotation_diff_deg)
        self.coverage_grid_shape = (int(coverage_grid_rows), int(coverage_grid_cols))
        self.image_size = image_size  # (width, height)

        self.accepted = []
        self.rejected = []
        self._rejection_counts = {}
        self._next_index = 0

    def new_record(self, stamp):
        record = FrameRecord(self._next_index, stamp)
        self._next_index += 1
        return record

    def is_pose_novel(self, rvec, tvec):
        """Section 9: a captured frame is only worth saving if the board
        moved meaningfully since the last accepted pose."""
        if not self.accepted:
            return True
        for record in self.accepted:
            if record.rvec is None or record.tvec is None:
                continue
            t_diff = float(np.linalg.norm(np.asarray(tvec).ravel() - np.asarray(record.tvec).ravel()))
            r_diff = _rotation_angle_diff(rvec, record.rvec)
            if t_diff < self.min_translation_diff_m and r_diff < self.min_rotation_diff_rad:
                return False
        return True

    def add_accepted(self, record):
        record.accepted = True
        self.accepted.append(record)

    def add_rejected(self, record, reason):
        record.accepted = False
        record.rejection_reason = reason
        self.rejected.append(record)
        self._rejection_counts[reason] = self._rejection_counts.get(reason, 0) + 1

    def rejection_counts(self):
        return dict(self._rejection_counts)

    def num_accepted(self):
        return len(self.accepted)

    def num_rejected(self):
        return len(self.rejected)

    def region_index_for_point(self, x, y):
        w, h = self.image_size
        rows, cols = self.coverage_grid_shape
        col = min(cols - 1, max(0, int(x / w * cols)))
        row = min(rows - 1, max(0, int(y / h * rows)))
        return row, col

    def coverage_grid_counts(self):
        rows, cols = self.coverage_grid_shape
        counts = np.zeros((rows, cols), dtype=np.int64)
        for record in self.accepted:
            if record.centre_px is None:
                continue
            r, c = self.region_index_for_point(record.centre_px[0], record.centre_px[1])
            counts[r, c] += 1
        return counts


def _rotation_angle_diff(rvec_a, rvec_b):
    Ra, _ = cv2.Rodrigues(np.asarray(rvec_a, dtype=np.float64))
    Rb, _ = cv2.Rodrigues(np.asarray(rvec_b, dtype=np.float64))
    R = Ra.T.dot(Rb)
    trace = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    return math.acos(trace)
