"""Physics-based base/arm actuator runtime; commands only, no pose teleportation."""
import numpy as np


ARM_DELTA = np.array([.10, .15, -.20, .10, .10, -.10])
BASE_COMMAND = np.array([.15, .10, .20])
CASES = ('stationary', 'base-only', 'arm-only', 'combined')


def quintic(t, duration):
    if not np.isfinite(t) or not np.isfinite(duration) or duration <= 0:
        raise ValueError('Invalid trajectory time or duration')
    s = np.clip(t / duration, 0., 1.)
    return s**3 * (10. - 15.*s + 6.*s*s), 30.*s*s*(1.-s)**2 / duration


def reference(t, home, case):
    """Six-second reference after settling. Return base twist, seven q/dq targets."""
    home = np.asarray(home, dtype=float)
    if home.shape != (7,) or not np.isfinite(home).all() or case not in CASES or not np.isfinite(t):
        raise ValueError('Invalid tracking reference')
    delta = np.r_[ARM_DELTA, 0.] if case in ('arm-only', 'combined') else np.zeros(7)
    if t < 2.:
        s, ds = quintic(t, 2.)
    elif t < 3.:
        s, ds = 1., 0.
    else:
        a, da = quintic(t-3., 2.)
        s, ds = 1.-a, -da
    ramp = np.clip(min(t, 5.-t), 0., 1.)
    twist = BASE_COMMAND * ramp*ramp*(3.-2.*ramp) if case in ('base-only', 'combined') else np.zeros(3)
    return twist, home + delta*s, delta*ds


class DynamicActuatorRuntime:
    """Reuse the existing torque/traction path. Step at the model physics timestep."""
    def __init__(self, model, data, max_wheel_speed=12.):
        import mujoco
        from ..mecanum.controller import MecanumController
        from ..mujoco_controller import JointPDController
        if not 0 < model.opt.timestep <= .0005:
            raise ValueError('Explicit traction requires timestep <= 0.0005 s')
        self.model, self.data, self.mj = model, data, mujoco
        self.drive = MecanumController(model, max_wheel_speed=max_wheel_speed)
        self.arm = JointPDController(model, gravity_compensation=True)
        self.base_id = model.body('base_link').id
        self.limited = model.jnt_limited[self.arm.joint_ids].astype(bool)
        self.lower, self.upper = model.jnt_range[self.arm.joint_ids].T.copy()

    def state(self):
        """Fresh physical state; planar twist at base origin, expressed in yaw frame."""
        self.mj.mj_forward(self.model, self.data)
        root = self.data.joint('root_joint')
        w, x, y, z = root.qpos[3:7]
        yaw = np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z))
        c, s = np.cos(yaw), np.sin(yaw)
        spatial = np.zeros(6)
        self.mj.mj_objectVelocity(self.model, self.data, self.mj.mjtObj.mjOBJ_BODY, self.base_id, spatial, 0)
        vx, vy = root.qvel[:2]
        q, dq = self.arm.get_joint_state(self.data)
        tilt = np.arccos(np.clip(self.data.xmat[self.base_id].reshape(3, 3)[2, 2], -1., 1.))
        return dict(base_pose=np.r_[root.qpos[:2], yaw], base_twist=np.array([c*vx+s*vy, -s*vx+c*vy, spatial[2]]), q=q, dq=dq, wheels=self.drive.wheel_rates(self.data), tilt=float(tilt))

    def step(self, twist, q_ref, dq_ref):
        twist, q_ref, dq_ref = (np.asarray(v, dtype=float) for v in (twist, q_ref, dq_ref))
        if any(v.shape != (n,) or not np.isfinite(v).all() for v, n in zip((twist, q_ref, dq_ref), (3, 7, 7))):
            raise ValueError('Invalid actuator command')
        if np.any((q_ref[self.limited] < self.lower[self.limited]-1e-9) | (q_ref[self.limited] > self.upper[self.limited]+1e-9)):
            raise ValueError('Reference outside joint range')
        if np.linalg.norm(twist[:2]) > .5+1e-9 or abs(twist[2]) > 1.+1e-9 or np.max(np.abs(dq_ref[:6])) > 1.+1e-9:
            raise ValueError('Reference outside configured motion limits')
        if np.max(np.abs(self.drive.kin.inverse(twist))) > self.drive.max_wheel_speed+1e-9:
            raise ValueError('Reference exceeds configured wheel-speed limit')
        self.arm.set_target(q_ref, dq_ref)
        return self.drive.step(self.data, twist, self.arm)
