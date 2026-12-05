"""Compare URDF FK and Jacobians against MuJoCo, without stepping physics."""
import argparse
import json
from pathlib import Path
import numpy as np
from .forward_kinematics import RobotKinematics, DEFAULT_URDF, DEFAULT_TCP, WRIST, planar_transform
from .jacobian import whole_body_jacobian, finite_difference_jacobian


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--urdf', type=Path, default=DEFAULT_URDF)
    parser.add_argument('--model', type=Path, required=True)
    parser.add_argument('--tcp', default=DEFAULT_TCP)
    parser.add_argument('--samples', type=int, default=100)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    if args.samples < 1:
        parser.error('--samples must be positive')
    import mujoco
    robot = RobotKinematics(args.urdf, args.tcp)
    model = mujoco.MjModel.from_xml_path(str(args.model))
    data = mujoco.MjData(model)
    wrist = model.body(WRIST).id
    root = model.joint('root_joint').id
    if model.jnt_type[root] != mujoco.mjtJoint.mjJNT_FREE:
        raise ValueError('Expected free root_joint')
    ra, rd = int(model.jnt_qposadr[root]), int(model.jnt_dofadr[root])
    ids = [model.joint(name).id for name in robot.joint_names]
    if any(model.jnt_type[i] != mujoco.mjtJoint.mjJNT_HINGE for i in ids):
        raise ValueError('Expected six arm hinges')
    qa, da = model.jnt_qposadr[ids], model.jnt_dofadr[ids]
    # Fixed frames are fused in MJCF: reconstruct TCP from the actual wrist body.
    T_WE_local = robot.wrist_to_tcp()
    rng = np.random.default_rng(args.seed)
    lower, upper = robot.joint_limits.T
    ranges = model.jnt_range[ids]
    lower, upper = np.maximum(lower, ranges[:, 0]), np.minimum(upper, ranges[:, 1])
    errors = []
    home = np.array([-np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.])
    # First sample is a deterministic pose, not a claim about the runtime home.
    for k in range(args.samples):
        q = np.clip(home, lower, upper) if k == 0 else rng.uniform(lower, upper)
        base = np.zeros(3) if k == 0 else rng.uniform([-1., -1., -np.pi], [1., 1., np.pi])
        mujoco.mj_resetData(model, data)
        z = float(data.qpos[ra + 2])
        yaw = base[2]
        data.qpos[ra:ra + 7] = [base[0], base[1], z, np.cos(yaw / 2), 0., 0., np.sin(yaw / 2)]
        data.qpos[qa] = q
        mujoco.mj_forward(model, data)
        Rw = data.xmat[wrist].reshape(3, 3)
        p_ref = data.xpos[wrist] + Rw @ T_WE_local[:3, 3]
        R_ref = Rw @ T_WE_local[:3, :3]
        T = robot.forward(q, base, z)
        J = whole_body_jacobian(robot, q, base, z)
        J_fd = finite_difference_jacobian(robot, q, base, z)
        jp, jr = np.zeros((3, model.nv)), np.zeros((3, model.nv))
        mujoco.mj_jac(model, data, jp, jr, p_ref, wrist)
        # Free-joint translation is world-frame; planar yaw is about local/world Z.
        # Map body-frame planar translation to world free-joint velocity.
        B = np.zeros((model.nv, 9))
        B[rd:rd + 2, :2] = planar_transform(base)[:2, :2]
        B[rd + 5, 2] = 1.
        B[da, np.arange(3, 9)] = 1.
        J_ref = np.vstack((jp, jr)) @ B
        errors.append([np.linalg.norm(T[:3, 3] - p_ref), np.linalg.norm(T[:3, :3] - R_ref), np.max(np.abs(J - J_fd)), np.max(np.abs(J - J_ref))])
    names = ['position_m', 'rotation_frobenius', 'jacobian_fd_max_abs', 'jacobian_mujoco_max_abs']
    errors = np.asarray(errors)
    thresholds = np.array([1e-5, 1e-5, 1e-6, 1e-5])
    maxima = errors.max(axis=0)
    passed = bool(np.isfinite(errors).all() and np.all(maxima <= thresholds))
    report = {'model': str(args.model), 'urdf': str(args.urdf), 'tcp': args.tcp, 'samples': args.samples, 'seed': args.seed, 'max_errors': dict(zip(names, maxima.tolist())), 'thresholds': dict(zip(names, thresholds.tolist())), 'passed': passed, 'note': 'Planar kinematic poses, not dynamics or collision-free workspace tests. TCP fixed offset from URDF; MuJoCo wrist pose and native Jacobian are reference.'}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(report, indent=2) + '\n')
    print(json.dumps(report, indent=2))
    if not passed:
        raise SystemExit(1)


if __name__ == '__main__':
    main()
