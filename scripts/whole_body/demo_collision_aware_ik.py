"""Compare collision-aware QP with ordinary QP in a static MuJoCo scene."""
import argparse
from contextlib import contextmanager
from pathlib import Path
import tempfile
import time
import xml.etree.ElementTree as ET
import numpy as np
from .collision_constraints import CollisionSettings, MujocoClearanceOracle
from .collision_aware_ik import CollisionAwareIK
from .forward_kinematics import RobotKinematics
from .ik_weights import PRESETS, control_weights, motion_metrics
from .qp_inverse_kinematics import QPIK


@contextmanager
def scene_paths(physics, visual, box=None):
    """Insert an optional world box in temporary sibling XMLs (relative mesh paths intact)."""
    if box is None:
        yield Path(physics), Path(visual)
        return
    box = np.asarray(box, dtype=float)
    if box.shape != (6,) or not np.isfinite(box).all() or np.any(box[3:] <= 0):
        raise ValueError('Box requires world center xyz and positive half sizes hx hy hz')
    paths = []
    try:
        for path in (physics, visual):
            tree = ET.parse(path)
            ET.SubElement(tree.getroot().find('worldbody'), 'geom', name='planning_obstacle', type='box', pos=' '.join(map(str, box[:3])), size=' '.join(map(str, box[3:])), rgba='.8 .25 .15 1', group='2')
            with tempfile.NamedTemporaryFile(prefix='.collision_scene_', suffix='.xml', dir=Path(path).resolve().parent, delete=False) as f:
                paths.append(Path(f.name))
                tree.write(f, encoding='utf-8')
        yield tuple(paths)
    finally:
        for path in paths:
            path.unlink(missing_ok=True)


def prepare(urdf, physics, visual, policy_path, settings, variant='visual', backend='osqp', preset='balanced', max_iterations=300, initial_arm=None, initial_yaw=0., max_wheel_speed=12.):
    import mujoco
    from .collision_audit import audit
    from .collision_distance import CollisionDistance
    from .collision_policy import CollisionPolicy
    from .distance_jacobian import DistanceJacobian
    from ..record_mujoco_orbit import initialize_robot
    inventory = audit(urdf, physics, visual)
    if not inventory['inventory_passed']:
        raise ValueError(f'Collision inventory audit failed: {inventory["physics"]["issues"]}, {inventory["visual"]["issues"]}')
    path = physics if variant == 'physics' else visual
    model = mujoco.MjModel.from_xml_path(str(Path(path).resolve()))
    distance = CollisionDistance(model, path, inventory[variant], settings.cutoff_m)
    policy = CollisionPolicy.load(policy_path, distance.pairs)
    policy.require_resolved()
    jac = DistanceJacobian(distance)
    data = mujoco.MjData(model)
    initialize_robot(model, data)
    m = jac.velocity_map
    ra = m.root_qpos
    q = data.qpos[m.arm_qpos].copy() if initial_arm is None else np.asarray(initial_arm, dtype=float)
    base = np.r_[data.qpos[ra:ra+2], initial_yaw]
    z = float(data.qpos[ra+2])
    robot = RobotKinematics(urdf)
    ids = [model.joint(n).id for n in robot.joint_names]
    limits = model.jnt_range[ids].copy()
    limits[~model.jnt_limited[ids].astype(bool)] = [-np.inf, np.inf]
    solver = QPIK(robot, joint_limits=limits, backend=backend, weights=control_weights(preset), max_iterations=max_iterations, max_wheel_speed=max_wheel_speed)
    oracle = MujocoClearanceOracle(jac, policy, data, settings)
    return solver, oracle, q, base, z


def replay(oracle, result, target, z, hold):
    import mujoco
    import mujoco.viewer
    model = oracle.model
    data = oracle.set_pose(result.q_history[0], result.base_history[0], z)
    try:
        with mujoco.viewer.launch_passive(model, data) as viewer:
            with viewer.lock():
                viewer.opt.geomgroup[:] = 0
                viewer.opt.geomgroup[1:3] = 1
            for i, (q, b) in enumerate(zip(result.q_history, result.base_history)):
                if not viewer.is_running():
                    break
                with viewer.lock():
                    oracle.set_pose(q, b, z)
                    viewer.user_scn.ngeom = 1
                    mujoco.mjv_initGeom(viewer.user_scn.geoms[0], mujoco.mjtGeom.mjGEOM_SPHERE, np.full(3, .025), target[:3, 3].copy(), np.eye(3).ravel(), np.array([.1,.9,.2,.8], dtype=np.float32))
                viewer.sync()
                if i < len(result.dt_history):
                    time.sleep(result.dt_history[i])
            end = time.monotonic() + hold
            while viewer.is_running() and time.monotonic() < end:
                viewer.sync(); time.sleep(.05)
    finally:
        time.sleep(1.)  # Allow native viewer cleanup.


def common_arguments(p):
    for name in ('urdf', 'physics', 'visual', 'policy'):
        p.add_argument('--'+name, type=Path, required=True)
    p.add_argument('--config', type=Path, default=Path('configs/collision_controller.yaml'))
    p.add_argument('--backend', choices=['osqp','scipy'], default='osqp')
    p.add_argument('--max-iterations', type=int, default=300)
    p.add_argument('--preset', choices=PRESETS, default='balanced')
    p.add_argument('--box', type=float, nargs=6, metavar=('X','Y','Z','HX','HY','HZ'), help='Static obstacle, center + half sizes (metres)')


def main():
    from .validate_collision_aware_ik import audit_clearances
    from .validate_qp_ik import audit_history
    p = argparse.ArgumentParser(description=__doc__)
    common_arguments(p)
    p.add_argument('--variant', choices=['physics','visual'], default='visual')
    p.add_argument('--mode', choices=['arm','whole-body'], default='whole-body')
    p.add_argument('--task', choices=['position','pose'], default='pose')
    p.add_argument('--offset', type=float, nargs=3, default=[.1,0.,0.])
    p.add_argument('--initial-arm', type=float, nargs=6)
    p.add_argument('--initial-base-yaw', type=float, default=0.)
    p.add_argument('--max-wheel-speed', type=float, default=12.)
    p.add_argument('--solver', choices=['collision-aware','qp'], default='collision-aware')
    p.add_argument('--headless', action='store_true')
    p.add_argument('--hold', type=float, default=3.)
    args = p.parse_args()
    if not np.isfinite(args.hold) or args.hold < 0:
        p.error('Invalid hold duration')
    cfg = CollisionSettings.load(args.config)
    with scene_paths(args.physics, args.visual, args.box) as (physics, visual):
        solver, oracle, q, b, z = prepare(args.urdf, physics, visual, args.policy, cfg, args.variant, args.backend, args.preset, args.max_iterations, args.initial_arm, args.initial_base_yaw, args.max_wheel_speed)
        T = solver.robot.forward(q,b,z); T[:3,3] += args.offset
        target = T if args.task == 'pose' else T[:3,3]
        whole = args.mode == 'whole-body'
        controller = CollisionAwareIK(solver, oracle, cfg) if args.solver == 'collision-aware' else solver
        result = controller.solve(q,target,b,whole,z)
        report = audit_clearances(oracle,result,z,whole,cfg, samples=8)
        motion = audit_history(solver,result,whole)
        print(f'{result.status}: {result.iterations} iterations; TCP position={result.position_error_m:.6g} m, orientation={result.orientation_error_rad:.6g} rad')
        print('Clearance audit:',report)
        print('Motion audit:',motion)
        print('Motion allocation:', motion_metrics(result))
        if hasattr(result,'active_count_history'):
            print(f'Peak active pairs={np.max(result.active_count_history,initial=0)}; rejected steps={result.rejected_steps}; detail={result.detail}')
        # Baseline is diagnostic only. Never replay a known margin-violating path by default.
        if not args.headless and report['passed'] and motion['passed']:
            replay(oracle,result,T,z,args.hold)
        return 0 if result.converged and report['passed'] and motion['passed'] else 1


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        raise SystemExit(130)
