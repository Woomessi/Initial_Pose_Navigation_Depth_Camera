from __future__ import division, print_function

"""Section 16: calibration sample recording.

Every accepted (and rejected) observation is preserved -- including the
original and annotated images -- so a poor result can be diagnosed, and
individual outliers removed, without repeating the physical experiment
(sections 16, 27).
"""

import os

from extrinsic_calibration_eyeInHand import utils
from extrinsic_calibration_eyeInHand.transforms import decompose


class Sample(object):
    def __init__(self, index):
        self.index = index
        self.image_stamp = None
        self.robot_stamp = None
        self.robot_pose_topic = None
        self.robot_moving_frame = None
        self.robot_transform = None          # 4x4: B_T_H (H = end-effector or tooltip)
        self.checkerboard_transform = None   # 4x4: C_T_G
        self.reprojection_stats = None
        self.image_centre_px = None
        self.image_coverage_fraction = None
        self.checkerboard_distance_m = None
        self.checkerboard_tilt_deg = None
        self.robot_stability = None
        self.visual_stability = None
        self.accepted = False
        self.rejection_reason = None
        self.active = True
        self.removal_reason = None
        self.original_image_path = None
        self.annotated_image_path = None

    def to_dict(self):
        d = {
            'index': self.index,
            'image_stamp': self.image_stamp,
            'robot_stamp': self.robot_stamp,
            'robot_pose_topic': self.robot_pose_topic,
            'robot_moving_frame': self.robot_moving_frame,
            'reprojection_stats': self.reprojection_stats,
            'image_centre_px': self.image_centre_px,
            'image_coverage_fraction': self.image_coverage_fraction,
            'checkerboard_distance_m': self.checkerboard_distance_m,
            'checkerboard_tilt_deg': self.checkerboard_tilt_deg,
            'robot_stability': self.robot_stability,
            'visual_stability': self.visual_stability,
            'accepted': self.accepted,
            'rejection_reason': self.rejection_reason,
            'active': self.active,
            'removal_reason': self.removal_reason,
            'original_image_path': self.original_image_path,
            'annotated_image_path': self.annotated_image_path,
        }
        if self.robot_transform is not None:
            t, q = decompose(self.robot_transform)
            d['robot_transform'] = {'translation': t, 'quaternion': q}
        if self.checkerboard_transform is not None:
            t, q = decompose(self.checkerboard_transform)
            d['checkerboard_transform'] = {'translation': t, 'quaternion': q}
        return d

    @classmethod
    def from_dict(cls, d):
        from extrinsic_calibration_eyeInHand.transforms import compose
        s = cls(d['index'])
        for key in ('image_stamp', 'robot_stamp', 'robot_pose_topic', 'robot_moving_frame',
                    'reprojection_stats', 'image_centre_px', 'image_coverage_fraction',
                    'checkerboard_distance_m', 'checkerboard_tilt_deg', 'robot_stability',
                    'visual_stability', 'accepted', 'rejection_reason', 'active',
                    'removal_reason', 'original_image_path', 'annotated_image_path'):
            if key in d:
                setattr(s, key, d[key])
        if 'robot_transform' in d:
            rt = d['robot_transform']
            s.robot_transform = compose(rt['translation'], rt['quaternion'])
        if 'checkerboard_transform' in d:
            ct = d['checkerboard_transform']
            s.checkerboard_transform = compose(ct['translation'], ct['quaternion'])
        return s


class SessionRecorder(object):
    def __init__(self, base_directory, session_name=None, session_kind='calibration'):
        self.session_kind = session_kind
        session_name = session_name or ('session_%s' % utils.session_timestamp())
        self.session_dir = utils.ensure_dir(os.path.join(base_directory, session_name))
        self.images_accepted_dir = utils.ensure_dir(os.path.join(self.session_dir, 'images', 'accepted'))
        self.images_rejected_dir = utils.ensure_dir(os.path.join(self.session_dir, 'images', 'rejected'))
        self.images_annotated_dir = utils.ensure_dir(os.path.join(self.session_dir, 'images', 'annotated'))
        self.samples = []
        self._next_index = 0

    def new_sample(self):
        s = Sample(self._next_index)
        self._next_index += 1
        return s

    def add(self, sample, original_image=None, annotated_image=None):
        subdir = self.images_accepted_dir if sample.accepted else self.images_rejected_dir
        if original_image is not None:
            path = os.path.join(subdir, 'sample_%04d.png' % sample.index)
            utils.save_image(path, original_image)
            sample.original_image_path = path
        if annotated_image is not None:
            path = os.path.join(self.images_annotated_dir, 'sample_%04d_annotated.png' % sample.index)
            utils.save_image(path, annotated_image)
            sample.annotated_image_path = path
        self.samples.append(sample)
        return sample

    def remove(self, index, reason='manual_removal'):
        for s in self.samples:
            if s.index == index:
                s.active = False
                s.removal_reason = reason
                return True
        return False

    def clear(self):
        self.samples = []

    def active_samples(self):
        return [s for s in self.samples if s.active and s.accepted]

    def accepted_samples(self):
        return [s for s in self.samples if s.accepted]

    def save(self, extra_metadata=None):
        data = {
            'session_kind': self.session_kind,
            'num_samples': len(self.samples),
            'num_accepted': len(self.accepted_samples()),
            'num_active': len(self.active_samples()),
            'samples': [s.to_dict() for s in self.samples],
        }
        if extra_metadata:
            data['metadata'] = extra_metadata
        path = os.path.join(self.session_dir, 'samples.yaml')
        utils.save_yaml(path, data)
        return path

    @classmethod
    def load(cls, session_dir):
        path = os.path.join(session_dir, 'samples.yaml')
        data = utils.load_yaml(path)
        recorder = cls.__new__(cls)
        recorder.session_kind = data.get('session_kind', 'calibration')
        recorder.session_dir = session_dir
        recorder.images_accepted_dir = os.path.join(session_dir, 'images', 'accepted')
        recorder.images_rejected_dir = os.path.join(session_dir, 'images', 'rejected')
        recorder.images_annotated_dir = os.path.join(session_dir, 'images', 'annotated')
        recorder.samples = [Sample.from_dict(d) for d in data['samples']]
        recorder._next_index = (max([s.index for s in recorder.samples]) + 1) if recorder.samples else 0
        recorder.metadata = data.get('metadata', {})
        return recorder
