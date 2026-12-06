"""Positive-separation distance derivatives in the planar whole-body velocity basis."""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class DistanceJacobianResult:
    distance: float
    capped: bool
    gradient: np.ndarray | None
    status: str


def witness_gradient(point_a, point_b, jac_a, jac_b):
    """Return a 1-D gradient: n.T @ (J_b - J_a), in common world coordinates."""
    a, b, ja, jb = map(lambda x: np.asarray(x, dtype=float), (point_a, point_b, jac_a, jac_b))
    if a.shape != (3,) or b.shape != (3,) or ja.ndim != 2 or ja.shape[0] != 3 or ja.shape != jb.shape:
        raise ValueError('Invalid witness or point Jacobian shape')
    if not all(np.isfinite(x).all() for x in (a, b, ja, jb)):
        raise ValueError('Nonfinite witness or point Jacobian')
    delta = b - a
    length = np.linalg.norm(delta)
    if length <= 1e-9:
        raise ValueError('Coincident witnesses do not define a separation normal')
    return (delta / length) @ (jb - ja)


class PlanarVelocityMap:
    """Map [vx_body, vy_body, wz, six arm rates] into native MuJoCo qvel.

    Gripper, wheels and rocker are held fixed; root must be upright.
    """
    def __init__(self, model, arm_names=None, root_name='root_joint'):
        import mujoco
        if arm_names is None:
            from .forward_kinematics import ARM_JOINTS
            arm_names = ARM_JOINTS
        self.model = model
        root = model.joint(root_name).id
        ids = [model.joint(name).id for name in arm_names]
        if model.jnt_type[root] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError('Expected a free root joint')
        if len(ids) != 6 or len(set(ids)) != 6 or any(model.jnt_type[i] != mujoco.mjtJoint.mjJNT_HINGE for i in ids):
            raise ValueError('Expected six distinct arm hinges')
        self.root_qpos = int(model.jnt_qposadr[root])
        self.root_dof = int(model.jnt_dofadr[root])
        self.arm_qpos = np.asarray(model.jnt_qposadr[ids], dtype=int)
        self.arm_dofs = np.asarray(model.jnt_dofadr[ids], dtype=int)

    def matrix(self, data):
        import mujoco
        quat = data.qpos[self.root_qpos + 3:self.root_qpos + 7]
        if not np.isfinite(quat).all() or not np.isclose(np.linalg.norm(quat), 1., atol=1e-8):
            raise ValueError('Expected normalized root quaternion')
        R = np.empty(9)
        mujoco.mju_quat2Mat(R, quat)
        R = R.reshape(3, 3)
        if not np.allclose(R[:, 2], [0., 0., 1.], atol=1e-8, rtol=0.):
            raise ValueError('Planar velocity map requires zero roll and pitch')
        B = np.zeros((self.model.nv, 9))
        rd = self.root_dof
        B[rd:rd + 2, :2] = R[:2, :2]
        B[rd + 5, 2] = 1.
        B[self.arm_dofs, np.arange(3, 9)] = 1.
        return B

    def point_jacobian(self, data, body, point, B):
        import mujoco
        if body == 0:
            return np.zeros((3, 9))
        jp = np.zeros((3, self.model.nv))
        mujoco.mj_jac(self.model, data, jp, None, np.asarray(point, dtype=float), body)
        return jp @ B


class DistanceJacobian:
    """Witness-based local derivative; positive witnesses do not certify smoothness."""
    def __init__(self, backend, velocity_map=None):
        self.backend = backend
        self.velocity_map = velocity_map or PlanarVelocityMap(backend.model)
        if self.velocity_map.model is not backend.model:
            raise ValueError('Backend and velocity map must share a model')

    def query(self, data, geom_a, geom_b, B=None):
        result = self.backend.query(data, geom_a, geom_b)
        if result.capped:
            return DistanceJacobianResult(result.distance, True, None, 'capped')
        if result.witnesses is None or result.distance <= 1e-9:
            return DistanceJacobianResult(result.distance, False, None, 'nonpositive_or_no_witness')
        if B is None:
            B = self.velocity_map.matrix(data)
        model = self.backend.model
        a, b = (int(model.geom_bodyid[self.backend.geometry_ids[g]]) for g in (geom_a, geom_b))
        pa, pb = result.witnesses
        ja = self.velocity_map.point_jacobian(data, a, pa, B)
        jb = self.velocity_map.point_jacobian(data, b, pb, B)
        gradient = witness_gradient(pa, pb, ja, jb)
        return DistanceJacobianResult(result.distance, False, gradient, 'available')

    def evaluate(self, data):
        B = self.velocity_map.matrix(data)
        return [self.query(data, p['geom_a'], p['geom_b'], B) for p in self.backend.pairs]
