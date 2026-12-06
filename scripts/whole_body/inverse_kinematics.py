"""NumPy-only damped differential IK and iterative Cartesian pose solving."""
from dataclasses import dataclass
import numpy as np
from .forward_kinematics import planar_transform, vector
from .jacobian import arm_jacobian, whole_body_jacobian
from .pose_error import pose_error, validate_transform
from .ik_weights import positive_vector


def damped_least_squares(J, twist, damping=.05):
    """Solve min ||J u - twist||² + damping² ||u||², without inversion."""
    J, twist = np.asarray(J, dtype=float), np.asarray(twist, dtype=float)
    if J.ndim != 2 or not all(J.shape) or twist.shape != (J.shape[0],) or not np.isfinite(J).all() or not np.isfinite(twist).all() or not np.isfinite(damping) or damping <= 0:
        raise ValueError('Expected finite Jacobian, matching twist and positive damping')
    return J.T @ np.linalg.solve(J @ J.T + damping**2 * np.eye(J.shape[0]), twist)


def weighted_damped_least_squares(J, twist, damping=.05, weights=None):
    """Minimize ||J u - twist||² + damping² sum_i weights_i u_i².

    Task scaling, if needed, must already be applied to J and twist.
    Whiten u with W^{-1/2}; use the original task-space DLS solve.
    """
    J = np.asarray(J, dtype=float)
    if J.ndim != 2 or not all(J.shape):
        raise ValueError('Expected nonempty matrix')
    if weights is None:
        return damped_least_squares(J, twist, damping)
    weights = positive_vector(weights, J.shape[1], 'weights')
    if np.all(weights == 1.):
        return damped_least_squares(J, twist, damping)
    scale = 1. / np.sqrt(weights)
    return scale * damped_least_squares(J * scale[None, :], twist, damping)


def integrate_base(base_pose, body_twist, dt):
    """Exact SE(2) integration for a constant body-frame twist over dt."""
    base, u = vector(base_pose, 3), vector(body_twist, 3)
    if not np.isfinite(dt) or dt < 0:
        raise ValueError('Expected finite nonnegative dt')
    a = dt * u[2]
    # sin(a)/a and (1-cos(a))/a, stable also at zero.
    A, B = np.sinc(a / np.pi), .5 * a * np.sinc(a / (2 * np.pi))**2
    delta = dt * np.array([[A, -B], [B, A]]) @ u[:2]
    xy = base[:2] + planar_transform(base)[:2, :2] @ delta
    return np.r_[xy, base[2] + a]


@dataclass(frozen=True)
class IKResult:
    q: np.ndarray
    base_pose: np.ndarray
    converged: bool
    status: str
    iterations: int
    position_error_m: float
    orientation_error_rad: float
    q_history: np.ndarray
    base_history: np.ndarray


class DampedIK:
    """Fixed base or whole-body IK; targets always expressed in world frame.

    Position-only targets are 3-vectors. Pose targets are 4x4 transforms.
    The base z is fixed. Arm bounds are hard configuration guards, not a QP.
    """
    def __init__(self, robot, damping=.05, orientation_length=.3, gain=4., dt=.05, max_iterations=600, position_tolerance=1e-3, orientation_tolerance=np.deg2rad(.5), max_arm_speed=1., max_base_speed=.5, max_yaw_speed=1., joint_limits=None, weights=None):
        self.robot = robot
        self.weights = np.ones(9) if weights is None else positive_vector(weights, 9, 'weights')
        vals = [damping, orientation_length, gain, dt, position_tolerance, orientation_tolerance, max_arm_speed, max_base_speed, max_yaw_speed]
        if not np.isfinite(vals).all() or min(vals) <= 0 or not isinstance(max_iterations, (int, np.integer)) or max_iterations < 1:
            raise ValueError('Expected positive finite IK settings and iterations')
        self.damping, self.orientation_length, self.gain, self.dt = damping, orientation_length, gain, dt
        self.max_iterations, self.position_tolerance, self.orientation_tolerance = max_iterations, position_tolerance, orientation_tolerance
        self.max_arm_speed, self.max_base_speed, self.max_yaw_speed = max_arm_speed, max_base_speed, max_yaw_speed
        self.joint_limits = np.asarray(robot.joint_limits if joint_limits is None else joint_limits, dtype=float).copy()
        if self.joint_limits.shape != (6, 2) or np.isnan(self.joint_limits).any() or np.any(self.joint_limits[:, 0] >= self.joint_limits[:, 1]):
            raise ValueError('Expected ordered (6, 2) joint limits')
        self.joint_limits[:, 0] = np.maximum(self.joint_limits[:, 0], robot.joint_limits[:, 0])
        self.joint_limits[:, 1] = np.minimum(self.joint_limits[:, 1], robot.joint_limits[:, 1])
        if np.any(self.joint_limits[:, 0] >= self.joint_limits[:, 1]):
            raise ValueError('Empty intersection of joint limits')

    def _target(self, target):
        target = np.asarray(target, dtype=float)
        return vector(target, 3) if target.shape == (3,) else validate_transform(target)

    def _error(self, q, base, z, target):
        T = self.robot.forward(q, base, z)
        return target - T[:3, 3] if target.shape == (3,) else pose_error(T, target)

    def _scale(self, error):
        return np.r_[np.ones(3), np.full(3, self.orientation_length)] if len(error) == 6 else np.ones(3)

    def _velocity(self, q, base, z, error, whole_body):
        if whole_body:
            J = whole_body_jacobian(self.robot, q, base, z)
        else:
            R = planar_transform(base)[:3, :3]
            J0 = arm_jacobian(self.robot, q)
            J = np.vstack((R @ J0[:3], R @ J0[3:]))
        s = self._scale(error)
        weights = self.weights if whole_body else self.weights[3:]
        u = weighted_damped_least_squares(s[:, None] * J[:len(error)], self.gain * s * error, self.damping, weights)
        # Scale the entire step to preserve the DLS direction before joint guards.
        factor = max(1., np.max(np.abs(u[-6:])) / self.max_arm_speed)
        if whole_body:
            factor = max(factor, np.linalg.norm(u[:2]) / self.max_base_speed, abs(u[2]) / self.max_yaw_speed)
        return u / factor

    def differential_step(self, q, base_pose, target, whole_body=False, base_z=0.):
        """Return bounded-speed DLS velocity (6 arm or 9 whole-body coordinates).

        This is not a collision-aware or joint-position-constrained command.
        """
        q, base, target = vector(q, 6), vector(base_pose, 3), self._target(target)
        return self._velocity(q, base, base_z, self._error(q, base, base_z, target), whole_body)

    def solve(self, q, target, base_pose=(0., 0., 0.), whole_body=False, base_z=0.):
        q, base, target = vector(q, 6).copy(), vector(base_pose, 3).copy(), self._target(target)
        lower, upper = self.joint_limits.T
        if np.any(q < lower) or np.any(q > upper):
            raise ValueError('Initial arm configuration violates joint limits')
        qs, bases = [q.copy()], [base.copy()]
        status = 'max_iterations'
        for k in range(self.max_iterations + 1):
            error = self._error(q, base, base_z, target)
            ep = float(np.linalg.norm(error[:3]))
            er = float(np.linalg.norm(error[3:])) if len(error) == 6 else 0.
            if ep <= self.position_tolerance and er <= self.orientation_tolerance:
                status = 'converged'
                break
            if k == self.max_iterations:
                break
            u = self._velocity(q, base, base_z, error, whole_body)
            scale = self._scale(error)
            merit = np.linalg.norm(scale * error)
            # Backtracking on scaled Cartesian error. Projection is a simple
            # configuration guard; it does not solve bounded least squares.
            accepted = False
            for j in range(12):
                dt = self.dt * .5**j
                q_new = np.clip(q + dt * u[-6:], lower, upper)
                base_new = integrate_base(base, u[:3], dt) if whole_body else base.copy()
                new_error = self._error(q_new, base_new, base_z, target)
                if np.linalg.norm(scale * new_error) < merit - 1e-12:
                    q, base = q_new, base_new
                    qs.append(q.copy()); bases.append(base.copy())
                    accepted = True
                    break
            if not accepted:
                status = 'stalled'
                break
        return IKResult(q.copy(), base.copy(), status == 'converged', status, len(qs) - 1, ep, er, np.asarray(qs), np.asarray(bases))
