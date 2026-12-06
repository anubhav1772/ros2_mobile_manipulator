"""Cartesian error compatible with the geometric [linear; angular] Jacobian."""
import numpy as np


def rotation_log(R):
    """Principal SO(3) logarithm as a rotation vector, including near pi."""
    R = np.asarray(R, dtype=float)
    if R.shape != (3, 3) or not np.isfinite(R).all() or not np.allclose(R.T @ R, np.eye(3), atol=1e-7, rtol=0) or not np.isclose(np.linalg.det(R), 1., atol=1e-7, rtol=0):
        raise ValueError('Expected a proper rotation matrix')
    v = .5 * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    s, c = np.linalg.norm(v), np.clip((np.trace(R) - 1.) / 2., -1., 1.)
    theta = np.arctan2(s, c)
    if theta < 1e-7:
        return v
    if np.pi - theta < 1e-5:
        _, axes = np.linalg.eigh((R + R.T) / 2.)
        axis = axes[:, -1]
        if s > 1e-12 and axis @ v < 0:
            axis = -axis
        return theta * axis
    return (theta / s) * v


def validate_transform(T):
    T = np.asarray(T, dtype=float)
    if T.shape != (4, 4) or not np.isfinite(T).all() or not np.allclose(T[3], [0., 0., 0., 1.], atol=1e-10, rtol=0):
        raise ValueError('Expected a finite homogeneous transform')
    rotation_log(T[:3, :3])
    return T


def pose_error(current, target):
    """[p_target-p_current; Log(R_target R_current.T)] in the common frame."""
    current, target = validate_transform(current), validate_transform(target)
    return np.r_[target[:3, 3] - current[:3, 3], rotation_log(target[:3, :3] @ current[:3, :3].T)]
