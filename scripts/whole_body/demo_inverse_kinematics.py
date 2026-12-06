"""Replay a kinematic IK path in MuJoCo; no dynamics or collision avoidance."""
import argparse
from pathlib import Path
import time
import numpy as np
from .forward_kinematics import RobotKinematics, WRIST
from .inverse_kinematics import DampedIK
from .pose_error import pose_error
from .ik_weights import PRESETS, control_weights, motion_metrics


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--urdf', type=Path, required=True)
    p.add_argument('--model', type=Path, required=True)
    p.add_argument('--mode', choices=['arm', 'whole-body'], default='whole-body')
    p.add_argument('--task', choices=['position', 'pose'], default='position')
    p.add_argument('--offset', type=float, nargs=3, default=[.3, .1, 0.], help='World-frame TCP displacement (m)')
    p.add_argument('--solver', choices=['dls', 'qp'], default='dls')
    p.add_argument('--backend', choices=['osqp', 'scipy'], default='osqp')
    p.add_argument('--max-wheel-speed', type=float, default=12.)
    p.add_argument('--max-base-speed', type=float, default=.5)
    p.add_argument('--max-yaw-speed', type=float, default=1.)
    p.add_argument('--max-arm-speed', type=float, default=1.)
    p.add_argument('--preset', choices=PRESETS, default='unweighted')
    p.add_argument('--base-weights', type=float, nargs=3, metavar=('VX', 'VY', 'YAW'))
    p.add_argument('--arm-weights', type=float, nargs=6)
    p.add_argument('--initial-arm', type=float, nargs=6, help='Optional initial UR5 joint angles in radians; default is runtime home')
    p.add_argument('--initial-base-yaw', type=float, help='Optional initial base yaw in radians')
    p.add_argument('--hold', type=float, default=3., help='Seconds to display final pose')
    p.add_argument('--headless', action='store_true')
    args = p.parse_args()
    if not np.isfinite(args.hold) or args.hold < 0:
        p.error('--hold must be finite and nonnegative')
    import mujoco
    from ..record_mujoco_orbit import initialize_robot
    robot = RobotKinematics(args.urdf)
    model = mujoco.MjModel.from_xml_path(str(args.model))
    data = mujoco.MjData(model)
    initialize_robot(model, data)
    root = model.joint('root_joint').id
    if model.jnt_type[root] != mujoco.mjtJoint.mjJNT_FREE:
        raise ValueError('Expected free root_joint')
    ra = int(model.jnt_qposadr[root])
    ids = [model.joint(n).id for n in robot.joint_names]
    qa = model.jnt_qposadr[ids]
    limits = model.jnt_range[ids].copy()
    limits[~model.jnt_limited[ids].astype(bool)] = [-np.inf, np.inf]
    q = data.qpos[qa].copy() if args.initial_arm is None else np.asarray(args.initial_arm, dtype=float)
    w, x, y, zq = data.qpos[ra+3:ra+7]
    if abs(x) > 1e-8 or abs(y) > 1e-8:
        raise ValueError('Expected planar root orientation')
    base = np.r_[data.qpos[ra:ra+2], 2 * np.arctan2(zq, w)]
    if args.initial_base_yaw is not None:
        if not np.isfinite(args.initial_base_yaw):
            p.error('--initial-base-yaw must be finite')
        base[2] = args.initial_base_yaw
    z = float(data.qpos[ra+2])
    target = robot.forward(q, base, z)
    target[:3, 3] += np.asarray(args.offset)
    scales = (args.max_base_speed, args.max_base_speed, args.max_yaw_speed, *([args.max_arm_speed] * 6))
    weights = control_weights(args.preset, speed_scales=scales, base_weights=args.base_weights, arm_weights=args.arm_weights)
    settings = dict(joint_limits=limits, weights=weights, max_base_speed=args.max_base_speed, max_yaw_speed=args.max_yaw_speed, max_arm_speed=args.max_arm_speed)
    if args.solver == 'qp':
        from .qp_inverse_kinematics import QPIK
        solver = QPIK(robot, max_wheel_speed=args.max_wheel_speed, backend=args.backend, **settings)
    else:
        solver = DampedIK(robot, **settings)
    result = solver.solve(q, target if args.task == 'pose' else target[:3, 3], base, args.mode == 'whole-body', z)
    print(f'Solver: {args.solver}; preset: {args.preset}; cost diagonal: {weights}')
    if args.solver == 'qp':
        from .validate_qp_ik import audit_history
        audit = audit_history(solver, result, args.mode == 'whole-body')
        print(f'QP motion constraint audit: {audit}')
        if not audit['passed']:
            return 1
    metrics = motion_metrics(result)
    print(f"Base path: {metrics['base_path_m']:.6f} m; yaw travel: {np.rad2deg(metrics['base_yaw_travel_rad']):.3f} deg; total arm joint travel: {np.rad2deg(metrics['arm_travel_rad']):.3f} deg")
    print(f"Arm joint travel (deg): {np.rad2deg(metrics['arm_joint_travel_rad'])}")
    wrist = model.body(WRIST).id
    local = robot.wrist_to_tcp()
    worst_pos, worst_rot = 0., 0.

    def set_pose(q, base):
        nonlocal worst_pos, worst_rot
        yaw = base[2]
        data.qpos[ra:ra+7] = [base[0], base[1], z, np.cos(yaw/2), 0., 0., np.sin(yaw/2)]
        data.qpos[qa] = q
        data.qvel[:] = 0.
        mujoco.mj_forward(model, data)
        native = np.eye(4)
        R = data.xmat[wrist].reshape(3, 3)
        native[:3, :3] = R @ local[:3, :3]
        native[:3, 3] = data.xpos[wrist] + R @ local[:3, 3]
        error = pose_error(native, robot.forward(q, base, z))
        worst_pos = max(worst_pos, np.linalg.norm(error[:3]))
        worst_rot = max(worst_rot, np.linalg.norm(error[3:]))
        return native

    # Verify all poses headlessly before optionally opening the viewer.
    for qi, bi in zip(result.q_history, result.base_history):
        native = set_pose(qi, bi)
    error = pose_error(native, target)
    print(f'{result.status}: {result.iterations} iterations; native TCP position error={np.linalg.norm(error[:3]):.6g} m; orientation error={np.linalg.norm(error[3:]):.6g} rad')
    print(f'Max URDF/MJCF discrepancy: {worst_pos:.6g} m, {worst_rot:.6g} rad')
    consistent = worst_pos <= 1e-5 and worst_rot <= 1e-5
    if not args.headless and consistent:
        import mujoco.viewer
        set_pose(result.q_history[0], result.base_history[0])
        with mujoco.viewer.launch_passive(model, data) as viewer:
            with viewer.lock():
                viewer.opt.geomgroup[:] = 0
                viewer.opt.geomgroup[1] = 1  # Visual geometries
                viewer.opt.geomgroup[2] = 1  # Floor
            for i, (qi, bi) in enumerate(zip(result.q_history, result.base_history)):
                if not viewer.is_running():
                    break
                with viewer.lock():
                    set_pose(qi, bi)
                    viewer.user_scn.ngeom = 1
                    mujoco.mjv_initGeom(viewer.user_scn.geoms[0], mujoco.mjtGeom.mjGEOM_SPHERE, np.array([.025, .025, .025]), target[:3, 3].copy(), np.eye(3).ravel(), np.array([.1, .9, .2, .8], dtype=np.float32))
                viewer.sync()
                if i + 1 < len(result.q_history):
                    time.sleep(result.dt_history[i] if args.solver == 'qp' else solver.dt)
            end_time = time.monotonic() + args.hold
            while viewer.is_running() and time.monotonic() < end_time:
                viewer.sync()
                time.sleep(.05)
        # Allow native viewer thread cleanup before interpreter exit.
        time.sleep(1.0)
    return 0 if result.converged and consistent else 1


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print('\nIK demo terminated by user.')
        raise SystemExit(130)
