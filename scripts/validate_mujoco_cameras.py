"""Check camera extrinsics and optionally capture registered RGB-D arrays."""
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import mujoco
import numpy as np
from camera_frames import CAMERA_NAMES, OPTICAL_TO_GL, camera_intrinsics, fixed_transform, load_config
from record_mujoco_orbit import initialize_robot


def world_optical(data, cid):
    T = np.eye(4)
    T[:3, :3] = data.cam_xmat[cid].reshape(3, 3) @ OPTICAL_TO_GL
    T[:3, 3] = data.cam_xpos[cid]
    return T


def body_pose(data, bid):
    T = np.eye(4)
    T[:3, :3] = data.xmat[bid].reshape(3, 3)
    T[:3, 3] = data.xpos[bid]
    return T


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--model', type=Path, required=True)
    p.add_argument('--urdf', type=Path, required=True)
    p.add_argument('--output', type=Path, default=Path('outputs/evaluations/cameras'))
    p.add_argument('--geometry-only', action='store_true')
    args = p.parse_args()
    cfg = load_config()
    K, fovy = camera_intrinsics(cfg)
    model = mujoco.MjModel.from_xml_path(str(args.model))
    data = mujoco.MjData(model)
    initialize_robot(model, data)
    root = ET.parse(args.urdf).getroot()
    bodies = {model.body(i).name: i for i in range(1, model.nbody)}
    if model.ncam != 2:
        raise ValueError(f'Expected two cameras, got {model.ncam}')
    ids = {n: model.camera(n).id for n in CAMERA_NAMES}
    # Check attachment at home and after independent base/wrist perturbations.
    reference = data.qpos.copy()
    report = {n: {'max_position_error_m': 0., 'max_rotation_matrix_error': 0.} for n in CAMERA_NAMES}
    for case in ('home', 'base_shift', 'base_yaw', 'wrist_rotation'):
        data.qpos[:] = reference
        if case == 'base_shift':
            data.joint('root_joint').qpos[0] += 0.1
        elif case == 'base_yaw':
            data.joint('root_joint').qpos[3:] = [np.cos(0.2), 0., 0., np.sin(0.2)]
        elif case == 'wrist_rotation':
            data.joint('ur_arm_wrist_3_joint').qpos[0] += 0.15
        mujoco.mj_forward(model, data)
        for name, cid in ids.items():
            parent, T = fixed_transform(root, name+'_optical_frame', bodies)
            bid = bodies[parent]
            if model.cam_bodyid[cid] != bid:
                raise AssertionError(f'{name}: wrong parent body')
            expected = body_pose(data, bid) @ T
            actual = world_optical(data, cid)
            row = report[name]
            row['parent'] = parent
            row['max_position_error_m'] = max(row['max_position_error_m'], float(np.linalg.norm(expected[:3, 3]-actual[:3, 3])))
            row['max_rotation_matrix_error'] = max(row['max_rotation_matrix_error'], float(np.linalg.norm(expected[:3, :3]-actual[:3, :3])))
            if not np.isclose(model.cam_fovy[cid], fovy, atol=1e-6):
                raise AssertionError(f'{name}: FOV mismatch')
    data.qpos[:] = reference
    mujoco.mj_forward(model, data)
    args.output.mkdir(parents=True, exist_ok=True)
    renderer = None
    if not args.geometry_only:
        from PIL import Image
        renderer = mujoco.Renderer(model, height=cfg['height'], width=cfg['width'])
        opt = mujoco.MjvOption()
        opt.geomgroup[:] = 0
        opt.geomgroup[1:3] = 1
    try:
        for name, cid in ids.items():
            row = report[name]
            row['extrinsics_passed'] = row['max_position_error_m'] < 1e-6 and row['max_rotation_matrix_error'] < 1e-6
            row['T_world_optical'] = world_optical(data, cid).tolist()
            row['K'] = K.tolist()
            if renderer is None:
                continue
            renderer.disable_depth_rendering()
            renderer.update_scene(data, camera=name, scene_option=opt)
            rgb = renderer.render().copy()
            renderer.enable_depth_rendering()
            renderer.update_scene(data, camera=name, scene_option=opt)
            depth = renderer.render().copy()
            valid = np.isfinite(depth) & (depth >= cfg['near_m']) & (depth <= cfg['far_m'])
            # Mask the renderer's far-plane background, which is not a valid return.
            far_clip = model.vis.map.zfar * model.stat.extent
            valid &= depth < far_clip * 0.999
            expected_shape = (cfg['height'], cfg['width'])
            row['rgb_shape'] = list(rgb.shape)
            row['depth_shape'] = list(depth.shape)
            row['valid_depth_fraction'] = float(valid.mean())
            row['capture_passed'] = rgb.shape == (*expected_shape, 3) and rgb.dtype == np.uint8 and depth.shape == expected_shape and bool(valid.any()) and bool(rgb.max() > rgb.min())
            np.savez_compressed(args.output / f'{name}.npz', rgb=rgb, depth_m=np.where(valid, depth, np.nan), valid=valid, K=K, T_world_optical=world_optical(data, cid))
            Image.fromarray(rgb).save(args.output / f'{name}_rgb.png')
            preview = np.uint8(np.where(valid, np.clip(depth/cfg['far_m'], 0, 1)*255, 0))
            Image.fromarray(preview).save(args.output / f'{name}_depth_preview.png')
    finally:
        if renderer is not None:
            renderer.close()
    passed = all(r['extrinsics_passed'] and r.get('capture_passed', args.geometry_only) for r in report.values())
    result = dict(model=str(args.model), geometry_only=args.geometry_only, cameras=report, passed=passed)
    text = json.dumps(result, indent=2)
    print(text)
    (args.output / 'metrics.json').write_text(text+'\n')
    raise SystemExit(0 if passed else 1)


if __name__ == '__main__':
    main()
