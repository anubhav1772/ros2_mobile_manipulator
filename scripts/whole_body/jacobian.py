"""Geometric Jacobians: [linear velocity; angular velocity]."""
import numpy as np
from .forward_kinematics import planar_transform, vector


def arm_jacobian(robot, q):
    """6x6, both linear and angular velocity expressed in base frame."""
    T, origins, axes = robot.evaluate(q)
    return np.vstack((np.cross(axes, T[:3, 3] - origins).T, axes.T))


def whole_body_jacobian(robot, q, base_pose, base_z=0.):
    """6x9 world-frame geometric Jacobian; input base twist is body-frame.

    u = [vx_body, vy_body, wz, qdot_1, ..., qdot_6].
    The base is planar, with constant z and zero roll/pitch.
    """
    T_WB = planar_transform(base_pose, base_z)
    R = T_WB[:3, :3]
    T_BE = robot.forward(q)
    r = R @ T_BE[:3, 3]
    z = np.array([0., 0., 1.])
    J = np.zeros((6, 9))
    J[:3, :2] = R[:, :2]
    J[:3, 2] = np.cross(z, r)
    J[3:, 2] = z
    J_arm = arm_jacobian(robot, q)
    J[:3, 3:] = R @ J_arm[:3]
    J[3:, 3:] = R @ J_arm[3:]
    return J


def finite_difference_jacobian(robot, q, base_pose, base_z=0., eps=1e-6):
    """Central difference of TCP position and spatial angular velocity."""
    q, base_pose = vector(q, 6), vector(base_pose, 3)
    if not np.isfinite(eps) or eps <= 0:
        raise ValueError('eps must be positive and finite')
    T = robot.forward(q, base_pose, base_z)
    R = planar_transform(base_pose)[:3, :3]
    J = np.zeros((6, 9))
    for i in range(9):
        dq, db = np.zeros(6), np.zeros(3)
        if i < 2:
            db[:2] = R[:2, i] * eps
        elif i == 2:
            db[2] = eps
        else:
            dq[i - 3] = eps
        plus = robot.forward(q + dq, base_pose + db, base_z)
        minus = robot.forward(q - dq, base_pose - db, base_z)
        J[:3, i] = (plus[:3, 3] - minus[:3, 3]) / (2 * eps)
        W = ((plus[:3, :3] - minus[:3, :3]) / (2 * eps)) @ T[:3, :3].T
        W = (W - W.T) / 2
        J[3:, i] = [W[2, 1], W[0, 2], W[1, 0]]
    return J
