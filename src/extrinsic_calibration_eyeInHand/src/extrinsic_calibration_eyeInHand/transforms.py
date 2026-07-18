from __future__ import division, print_function

"""Coordinate-frame conventions (section 4).

Throughout this package, ``A_T_B`` means "the pose of frame B expressed in
frame A": it transforms a point from B-coordinates into A-coordinates,
``P_A = A_T_B * P_B``. A homogeneous transform is always represented as a
4x4 numpy array; translation/quaternion pairs are only used at the ROS
message boundary.

Composition follows directly: ``A_T_C = A_T_B . B_T_C``. Inversion of a
rigid transform ``A_T_B`` gives ``B_T_A = inverse(A_T_B)``.

This module is identical in shape and content to the eye-to-hand package's
transforms.py: the underlying linear algebra of rigid transforms does not
depend on which physical object (camera or checkerboard) is moving.
"""

import numpy as np


def quaternion_normalize(q):
    """q as (x, y, z, w). Raises ValueError if the norm is ~0."""
    q = np.asarray(q, dtype=np.float64)
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or norm < 1e-9:
        raise ValueError('Quaternion has near-zero or non-finite norm: %r' % (q,))
    return q / norm


def quaternion_to_matrix(q):
    """q as (x, y, z, w) -> 3x3 rotation matrix. Assumes q is normalized."""
    x, y, z, w = q
    xx, yy, zz = x * x, y * y, z * z
    xy, xz, yz = x * y, x * z, y * z
    wx, wy, wz = w * x, w * y, w * z
    return np.array([
        [1 - 2 * (yy + zz), 2 * (xy - wz), 2 * (xz + wy)],
        [2 * (xy + wz), 1 - 2 * (xx + zz), 2 * (yz - wx)],
        [2 * (xz - wy), 2 * (yz + wx), 1 - 2 * (xx + yy)],
    ], dtype=np.float64)


def matrix_to_quaternion(R):
    """3x3 rotation matrix -> (x, y, z, w), normalized."""
    R = np.asarray(R, dtype=np.float64)
    trace = np.trace(R)
    if trace > 0:
        s = 0.5 / np.sqrt(trace + 1.0)
        w = 0.25 / s
        x = (R[2, 1] - R[1, 2]) * s
        y = (R[0, 2] - R[2, 0]) * s
        z = (R[1, 0] - R[0, 1]) * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    return quaternion_normalize((x, y, z, w))


def quaternion_from_rpy(roll, pitch, yaw):
    """(roll, pitch, yaw) in radians -> (x, y, z, w), normalized.

    Fixed-axis convention R = Rz(yaw) . Ry(pitch) . Rx(roll), matching
    KDL's Rotation.GetRPY()/RPY() (used by lwr_controllers/PoseRPY, section
    6) and ROS tf's default quaternion_from_euler(..., axes='sxyz')."""
    cr, sr = np.cos(roll / 2.0), np.sin(roll / 2.0)
    cp, sp = np.cos(pitch / 2.0), np.sin(pitch / 2.0)
    cy, sy = np.cos(yaw / 2.0), np.sin(yaw / 2.0)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return quaternion_normalize((x, y, z, w))


def compose(translation, quaternion):
    """(x,y,z), (qx,qy,qz,qw) -> 4x4 homogeneous transform."""
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = quaternion_to_matrix(quaternion_normalize(quaternion))
    T[:3, 3] = np.asarray(translation, dtype=np.float64)
    return T


def decompose(T):
    """4x4 homogeneous transform -> ((x,y,z), (qx,qy,qz,qw))."""
    T = np.asarray(T, dtype=np.float64)
    translation = tuple(T[:3, 3].tolist())
    quaternion = tuple(matrix_to_quaternion(T[:3, :3]).tolist())
    return translation, quaternion


def invert(T):
    """Inverse of a rigid 4x4 transform (not a generic matrix inverse)."""
    T = np.asarray(T, dtype=np.float64)
    R = T[:3, :3]
    t = T[:3, 3]
    Tinv = np.eye(4, dtype=np.float64)
    Tinv[:3, :3] = R.T
    Tinv[:3, 3] = -R.T.dot(t)
    return Tinv


def rvec_tvec_to_matrix(rvec, tvec):
    """OpenCV solvePnP output (object->camera) -> 4x4 homogeneous transform,
    i.e. C_T_G for a checkerboard pose estimate."""
    import cv2
    R, _ = cv2.Rodrigues(np.asarray(rvec, dtype=np.float64))
    T = np.eye(4, dtype=np.float64)
    T[:3, :3] = R
    T[:3, 3] = np.asarray(tvec, dtype=np.float64).ravel()
    return T


def relative_rotation_angle_deg(R_mean, R_i):
    """Section 24: coordinate-independent rotational disagreement between
    two rotation matrices, via R_error = R_mean^-1 . R_i, converted to a
    single angle. Never subtract Euler angles."""
    R_error = R_mean.T.dot(R_i)
    cos_angle = (np.trace(R_error) - 1.0) / 2.0
    cos_angle = np.clip(cos_angle, -1.0, 1.0)
    return float(np.degrees(np.arccos(cos_angle)))


def relative_transform_error(T_mean, T_i):
    """Returns (translation_error_m, rotation_error_deg) between two 4x4
    transforms describing the same nominally-constant physical
    relationship (used for holdout / duplicate / stability checks)."""
    T_mean = np.asarray(T_mean, dtype=np.float64)
    T_i = np.asarray(T_i, dtype=np.float64)
    translation_error = float(np.linalg.norm(T_i[:3, 3] - T_mean[:3, 3]))
    rotation_error = relative_rotation_angle_deg(T_mean[:3, :3], T_i[:3, :3])
    return translation_error, rotation_error


def mean_transform(transforms):
    """Section 23/25: a simple, adequate mean for a set of transforms that
    are expected to be nearly identical (small dispersion): arithmetic mean
    of translations, and the quaternion-averaging (eigenvector) method for
    rotations, which is well-behaved for small angular spread and immune to
    sign ambiguity of the quaternion double-cover."""
    transforms = list(transforms)
    if not transforms:
        raise ValueError('mean_transform requires at least one transform')

    translations = np.array([T[:3, 3] for T in transforms], dtype=np.float64)
    mean_translation = translations.mean(axis=0)

    quats = []
    for T in transforms:
        _, q = decompose(T)
        quats.append(q)
    quats = np.asarray(quats, dtype=np.float64)
    # Resolve the double-cover sign ambiguity against the first sample so
    # that averaging does not cancel out antipodal representations of the
    # same rotation.
    ref = quats[0]
    signs = np.sign(quats.dot(ref))
    signs[signs == 0] = 1.0
    quats = quats * signs[:, None]

    M = quats.T.dot(quats)
    eigvals, eigvecs = np.linalg.eigh(M)
    mean_quat = eigvecs[:, np.argmax(eigvals)]
    mean_quat = quaternion_normalize(mean_quat)

    T_mean = np.eye(4, dtype=np.float64)
    T_mean[:3, :3] = quaternion_to_matrix(mean_quat)
    T_mean[:3, 3] = mean_translation
    return T_mean


def is_valid_rotation_matrix(R, tol=1e-3):
    R = np.asarray(R, dtype=np.float64)
    should_be_identity = R.dot(R.T)
    identity_error = np.max(np.abs(should_be_identity - np.eye(3)))
    det_error = abs(np.linalg.det(R) - 1.0)
    return identity_error < tol and det_error < tol
