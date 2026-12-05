"""Check model structure, LiDAR attachment, and range against the Gazebo panel world."""
import argparse
import json
from pathlib import Path
import tempfile
import time
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from camera_frames import fixed_transform
from mujoco_lidar import MujocoLidar
from record_mujoco_orbit import initialize_robot
from validate_gazebo_lidar import analyze


def load_panel_scene(model_path, world_path):
    """Copy the MJCF beside its mesh assets and add the three SDF panel boxes."""
    tree = ET.parse(model_path)
    worldbody = tree.getroot().find("worldbody")
    sdf = ET.parse(world_path).getroot()
    for name in ("front_panel", "left_panel", "right_panel"):
        panel = sdf.find(f"world/model[@name='{name}']")
        if panel is None:
            raise ValueError(f"Missing SDF panel: {name}")
        pose = np.fromstring(panel.findtext("pose"), sep=" ")
        size = np.fromstring(panel.findtext("link/collision/geometry/box/size"), sep=" ")
        if pose.shape != (6,) or not np.allclose(pose[3:], 0) or size.shape != (3,):
            raise ValueError(f"Unexpected panel geometry: {name}")
        ET.SubElement(worldbody, "geom", name=name, type="box", pos=" ".join(map(str, pose[:3])),
                      size=" ".join(map(str, size/2)), group="2", rgba="0.7 0.7 0.7 1")
    # Keep relative mesh paths intact; do not modify the committed MJCF.
    with tempfile.NamedTemporaryFile(suffix=".xml", dir=model_path.resolve().parent, delete=False) as f:
        path = Path(f.name)
    try:
        tree.write(path, encoding="utf-8", xml_declaration=True)
        return mujoco.MjModel.from_xml_path(str(path))
    finally:
        path.unlink(missing_ok=True)


def check_frame(model, data, root, lidar):
    bodies = {model.body(i).name: i for i in range(1, model.nbody) if model.body(i).name}
    parent, T = fixed_transform(root, "front_lidar_link", bodies)
    bid = bodies[parent]
    reference = data.qpos.copy()
    pos_error, rot_error = 0., 0.
    try:
        for case in ("home", "base_shift", "base_yaw", "arm_motion"):
            data.qpos[:] = reference
            base = data.joint("root_joint").qpos
            if case == "base_shift":
                base[:3] += [0.2, -0.1, 0.05]
            elif case == "base_yaw":
                base[3:] = [np.cos(0.2), 0, 0, np.sin(0.2)]
            elif case == "arm_motion":
                data.joint("ur_arm_shoulder_pan_joint").qpos[0] += 0.15
                data.joint("ur_arm_wrist_3_joint").qpos[0] += 0.15
            mujoco.mj_forward(model, data)
            Rb = data.xmat[bid].reshape(3, 3)
            p_expected = data.xpos[bid] + Rb @ T[:3, 3]
            R_expected = Rb @ T[:3, :3]
            pos_error = max(pos_error, float(np.linalg.norm(data.site_xpos[lidar.site_id] - p_expected)))
            rot_error = max(rot_error, float(np.linalg.norm(data.site_xmat[lidar.site_id].reshape(3, 3) - R_expected)))
    finally:
        data.qpos[:] = reference
        mujoco.mj_forward(model, data)
    attached = int(model.site_bodyid[lidar.site_id]) == bid
    return dict(parent=parent, parent_matches=attached, max_position_error_m=pos_error,
                max_rotation_matrix_error=rot_error, T_parent_lidar=T.tolist(),
                passed=bool(attached and pos_error < 1e-6 and rot_error < 1e-6))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--model", type=Path, required=True)
    p.add_argument("--urdf", type=Path, required=True)
    p.add_argument("--world", type=Path, default=Path("ridgeback_ur5_gazebo/worlds/perception_test_world.sdf"))
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--geometry", choices=("auto", "visual", "collision"), default="auto")
    p.add_argument("--tolerance", type=float, default=0.03)
    p.add_argument("--scans", type=int, default=3)
    args = p.parse_args()
    if args.scans < 1 or args.tolerance <= 0:
        p.error("Require positive scans and tolerance")
    root = ET.parse(args.urdf).getroot()
    model = load_panel_scene(args.model, args.world)
    data = mujoco.MjData(model)
    initialize_robot(model, data)
    # Explicitly reproduce the Gazebo forward-facing, open-gripper capture.
    data.joint("ur_arm_shoulder_pan_joint").qpos[0] = -np.pi/2
    master = data.joint("robotiq_85_left_knuckle_joint").id
    data.qpos[model.jnt_qposadr[master]] = 0.
    for i in range(model.neq):
        if model.eq_type[i] != mujoco.mjtEq.mjEQ_JOINT or model.eq_obj2id[i] != master:
            continue
        a, b = model.jnt_qposadr[model.eq_obj1id[i]], model.jnt_qposadr[master]
        data.qpos[a] = model.qpos0[a] + np.polynomial.polynomial.polyval(data.qpos[b]-model.qpos0[b], model.eq_data[i, :5])
    mujoco.mj_forward(model, data)
    lidar = MujocoLidar(model, geometry=args.geometry)
    frame = check_frame(model, data, root, lidar)
    mass_urdf = sum(float(m.get("value")) for m in root.findall("link/inertial/mass"))
    mass_mjcf = float(model.body_mass.sum())
    # mj_saveLastXML uses rounded decimal values; allow 1 g in saved XML.
    # This is a separate reload check, not a relaxation of dynamics thresholds.
    mass_error = abs(mass_urdf - mass_mjcf)
    checks = dict(dimensions=(model.nq, model.nv, model.nu, model.neq, model.ncam) == (24, 23, 7, 5, 2),
                  mass=mass_error <= 0.001, lidar_frame=frame["passed"],
                  camera_names={model.camera(i).name for i in range(model.ncam)} == {"base_d435i", "wrist_d435i"})
    scans, durations = [], []
    for _ in range(args.scans):
        start = time.perf_counter()
        scan = lidar.scan(data)
        durations.append(time.perf_counter()-start)
        scans.append(analyze(scan.points_local.reshape(-1, 3), lidar.width, lidar.height, "front_lidar_link", args.tolerance))
    checks["range_accuracy"] = all(r["passed"] for r in scans)
    panel_summary = {name: dict(min_hit_coverage=min(s["panels"][name]["nominal_hit_coverage"] for s in scans),
                                worst_p95_m=max((s["panels"][name]["p95_abs_range_error_m"] for s in scans if s["panels"][name]["p95_abs_range_error_m"] is not None), default=None))
                     for name in ("front", "left", "right")}
    args.output.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.output/"scan.npz", ranges_m=scan.ranges_m, points_local=scan.points_local,
                        geom_ids=scan.geom_ids, valid=scan.valid, origin_world=scan.origin_world,
                        rotation_world_lidar=scan.rotation_world_lidar, directions=lidar.directions)
    report = dict(model=str(args.model), mujoco_version=mujoco.__version__, geometry=lidar.geometry,
                  dimensions=dict(nq=model.nq, nv=model.nv, nu=model.nu, neq=model.neq, ncam=model.ncam),
                  mass_urdf_kg=mass_urdf, mass_mjcf_kg=mass_mjcf, mass_error_kg=mass_error,
                  lidar_frame=frame, panel_summary=panel_summary, valid_fraction=float(scan.valid.mean()),
                  robot_hit_fraction=float(np.mean(scan.valid & (model.geom_bodyid[np.maximum(scan.geom_ids, 0)] != 0))),
                  mean_scan_wall_s=float(np.mean(durations)), scans=args.scans, checks=checks,
                  passed=all(checks.values()))
    text = json.dumps(report, indent=2, allow_nan=False)
    print(text)
    (args.output/"metrics.json").write_text(text+"\n")
    raise SystemExit(0 if report["passed"] else 1)


if __name__ == "__main__":
    main()
