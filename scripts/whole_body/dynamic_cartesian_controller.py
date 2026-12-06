"""Measured-state differential QP control on the actuated, flat-floor V2 robot."""
from dataclasses import dataclass
import numpy as np
from .forward_kinematics import WRIST
from .pose_error import pose_error, validate_transform
from .ik_weights import control_weights
from .motion_constraints import LinearConstraints, motion_constraints
from .qp_inverse_kinematics import solve_qp
from .secondary_objectives import SecondarySettings, secondary_rows, refine_command


@dataclass(frozen=True)
class CartesianSettings:
    dt: float = .02
    gain: float = 2.
    damping: float = .05
    orientation_length: float = .3
    max_base_speed: float = .25
    max_yaw_speed: float = .4
    max_arm_speed: float = .5
    reference_lead: float = .06
    preset: str = 'balanced'
    backend: str = 'osqp'
    secondary: SecondarySettings = SecondarySettings()

    def __post_init__(self):
        values = np.array([self.dt, self.gain, self.damping, self.orientation_length, self.max_base_speed, self.max_yaw_speed, self.max_arm_speed, self.reference_lead])
        if not np.isfinite(values).all() or np.any(values <= 0) or self.max_base_speed > .5 or self.max_yaw_speed > 1. or self.max_arm_speed > 1.:
            raise ValueError('Invalid Cartesian settings or runtime velocity limits')
        if self.backend not in ('osqp', 'scipy'):
            raise ValueError('Unknown QP backend')
        control_weights(self.preset)
        if not isinstance(self.secondary, SecondarySettings):
            raise ValueError('Expected SecondarySettings')


def native_velocity_basis(nv, root_dof, arm_dofs, R, yaw):
    """Yaw-frame planar translation, world-z rotation, canonical arm hinges.

    MuJoCo free-joint translation rates are world-frame; angular rates are
    local to the free body. Actual root tilt is retained, not projected away.
    All other native velocities are omitted from the commanded subspace.
    """
    R = np.asarray(R, dtype=float)
    arm_dofs = np.asarray(arm_dofs, dtype=int)
    if R.shape != (3, 3) or not np.isfinite(R).all() or not np.isfinite(yaw) or arm_dofs.shape != (6,) or len(set(arm_dofs)) != 6 or root_dof < 0 or root_dof+6 > nv or np.any(arm_dofs < 0) or np.any(arm_dofs >= nv) or np.any((arm_dofs >= root_dof) & (arm_dofs < root_dof+6)):
        raise ValueError('Invalid native velocity basis')
    if not np.allclose(R.T @ R, np.eye(3), atol=1e-7) or not np.isclose(np.linalg.det(R), 1., atol=1e-7):
        raise ValueError('Expected proper rotation')
    B = np.zeros((nv, 9))
    c, s = np.cos(yaw), np.sin(yaw)
    B[root_dof:root_dof+2, :2] = [[c, -s], [s, c]]
    B[root_dof+3:root_dof+6, 2] = R.T @ [0., 0., 1.]
    B[arm_dofs, np.arange(3, 9)] = 1.
    return B


class NativeCartesianKinematics:
    def __init__(self, runtime, robot):
        self.runtime, self.robot = runtime, robot
        self.model, self.data, self.mj = runtime.model, runtime.data, runtime.mj
        self.wrist = self.model.body(WRIST).id
        self.local = validate_transform(robot.wrist_to_tcp()).copy()
        root = self.model.joint('root_joint').id
        if self.model.jnt_type[root] != self.mj.mjtJoint.mjJNT_FREE:
            raise ValueError('Expected free root')
        self.root_dof = int(self.model.jnt_dofadr[root])
        self.arm_dofs = np.array([self.model.jnt_dofadr[self.model.joint(n).id] for n in robot.joint_names], dtype=int)
        if not np.array_equal(self.arm_dofs, runtime.arm.qvel_ids[:6]):
            raise ValueError('URDF and actuator joint order differ')

    def pose(self, data=None):
        data = self.data if data is None else data
        R = data.xmat[self.wrist].reshape(3, 3)
        T = np.eye(4)
        T[:3, :3] = R @ self.local[:3, :3]
        T[:3, 3] = data.xpos[self.wrist] + R @ self.local[:3, 3]
        return T

    def basis(self, state):
        R = np.empty(9)
        self.mj.mju_quat2Mat(R, self.data.joint('root_joint').qpos[3:7])
        return native_velocity_basis(self.model.nv, self.root_dof, self.arm_dofs, R.reshape(3, 3), state['base_pose'][2])

    def jacobian(self, state):
        jp, jr = np.zeros((3, self.model.nv)), np.zeros((3, self.model.nv))
        self.mj.mj_jac(self.model, self.data, jp, jr, self.pose()[:3, 3].copy(), self.wrist)
        return np.vstack((jp, jr)) @ self.basis(state)


def reference_window(q, previous, limits, lead):
    """Bound accumulated reference lead; no modification of the physical state."""
    q, previous, limits = map(lambda a: np.asarray(a, dtype=float), (q, previous, limits))
    if q.shape != (6,) or previous.shape != (6,) or limits.shape != (6, 2) or not np.isfinite(q).all() or not np.isfinite(previous).all() or np.isnan(limits).any() or np.any(limits[:, 0] >= limits[:, 1]) or not np.isfinite(lead) or lead <= 0:
        raise ValueError('Invalid reference window')
    lo, hi = np.maximum(limits[:, 0], q-lead), np.minimum(limits[:, 1], q+lead)
    if np.any(lo > hi):
        raise ValueError('Measured joint state too far outside reference limits')
    return np.clip(previous, lo, hi), lo, hi


def reference_constraints(start, lo, hi, dt):
    A = np.column_stack((np.zeros((6, 3)), np.eye(6)))
    return LinearConstraints(A, (lo-start)/dt, (hi-start)/dt)


@dataclass(frozen=True)
class CartesianCommand:
    velocity: np.ndarray | None
    q_start: np.ndarray
    status: str
    max_violation: float | None
    reference_correction: float
    secondary_status: str = 'disabled'
    primary_twist_change: float = 0.


class DynamicCartesianController:
    def __init__(self, runtime, robot, settings=CartesianSettings()):
        self.runtime, self.settings = runtime, settings
        self.kin = NativeCartesianKinematics(runtime, robot)
        native = np.column_stack((runtime.lower[:6], runtime.upper[:6]))
        native[~runtime.limited[:6]] = [-np.inf, np.inf]
        self.limits = np.column_stack((np.maximum(native[:, 0], robot.joint_limits[:, 0]), np.minimum(native[:, 1], robot.joint_limits[:, 1])))
        if np.any(self.limits[:, 0] >= self.limits[:, 1]):
            raise ValueError('Empty intersection of native and URDF joint limits')
        nominal = np.asarray(settings.secondary.nominal)
        if settings.secondary.posture_weight > 0 and np.any((nominal < self.limits[:, 0]) | (nominal > self.limits[:, 1])):
            raise ValueError('Nominal posture outside effective joint limits')
        self.weights = control_weights(settings.preset, speed_scales=(settings.max_base_speed, settings.max_base_speed, settings.max_yaw_speed, *([settings.max_arm_speed]*6)))
        self.scale = np.r_[np.ones(3), np.full(3, settings.orientation_length)]
        self.q_ref = runtime.state()['q'].copy()

    def command(self, state, target, whole_body=True, extra=None):
        cfg = self.settings
        q = state['q'][:6]
        previous = self.q_ref[:6]
        # Leave a small numerical cushion relative to the strict actuator API.
        limits = self.limits.copy()
        limits[:, 0] += 1e-7
        limits[:, 1] -= 1e-7
        start, lo, hi = reference_window(q, previous, limits, cfg.reference_lead)
        correction = float(np.max(np.abs(start-previous)))
        constraints = motion_constraints(q, self.limits, cfg.dt, True, cfg.max_arm_speed, cfg.max_base_speed, cfg.max_yaw_speed, self.runtime.drive.max_wheel_speed, self.runtime.drive.kin)
        constraints = constraints.append(reference_constraints(start, lo, hi, cfg.dt))
        if not whole_body:
            A = np.column_stack((np.eye(3), np.zeros((3, 6))))
            constraints = constraints.append(LinearConstraints(A, np.zeros(3), np.zeros(3)))
        if extra is not None:
            constraints = constraints.append(extra)
        error = pose_error(self.kin.pose(), target)
        J = self.kin.jacobian(state)
        scaled_J = self.scale[:, None]*J
        primary = solve_qp(scaled_J, cfg.gain*self.scale*error, constraints, cfg.damping, self.weights, cfg.backend, 1e-7)
        step, secondary_status, primary_change = primary, 'disabled', 0.
        if cfg.secondary.enabled and primary.velocity is not None:
            rows, targets = secondary_rows(self.kin.robot, q, cfg.secondary, cfg.orientation_length)
            step, secondary_status, primary_change = refine_command(scaled_J, primary, constraints, rows, targets, cfg.damping, self.weights, cfg.backend)
        u = step.velocity
        if u is not None:
            # The QP tolerates tiny residuals; the actuator API is stricter.
            # Uniformly shrink only numerical-limit overshoot, rechecking all
            # constraints (including optional extra rows). No physical clipping.
            factor = max(1., np.linalg.norm(u[:2])/.5, abs(u[2]), np.max(np.abs(u[3:])), np.max(np.abs(self.runtime.drive.kin.inverse(u[:3])))/self.runtime.drive.max_wheel_speed)
            if factor > 1.:
                u = u/factor
            if not whole_body:
                u[:3] = 0.
            if constraints.violation(u) > 1e-7:
                return CartesianCommand(None, np.r_[start, self.q_ref[-1]], 'command_constraint_violation', constraints.violation(u), correction)
        if u is not None and cfg.secondary.enabled and primary.velocity is not None:
            primary_change = float(np.max(np.abs(scaled_J@(u-primary.velocity))))
            if secondary_status == 'refined' and primary_change > 1e-7:
                # Do not execute a secondary command that loses the primary task.
                return CartesianCommand(None, np.r_[start, self.q_ref[-1]], 'secondary_postprocessing_violation', None, correction, secondary_status, primary_change)
        violation = constraints.violation(u) if u is not None else step.max_violation
        return CartesianCommand(u, np.r_[start, self.q_ref[-1]], step.status, violation, correction, secondary_status, primary_change)

    def execute_substep(self, command, elapsed):
        """Interpolate the integrated reference at physics rate. Never write qpos."""
        if command.velocity is None or not 0. <= elapsed <= self.settings.dt+1e-12:
            raise ValueError('Invalid or unsuccessful Cartesian command')
        u = command.velocity
        q_ref = command.q_start + elapsed*np.r_[u[3:], 0.]
        self.runtime.step(u[:3], q_ref, np.r_[u[3:], 0.])
        self.q_ref = q_ref
