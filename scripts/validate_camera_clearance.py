import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from record_mujoco_orbit import initialize_robot


def evaluate_clearance(model, data, camera_geom_ids, gripper_geom_ids, samples=201):

    master_id = model.joint("robotiq_85_left_knuckle_joint").id
    master_adr = model.jnt_qposadr[master_id]

    mimic_constraints = [
        i for i in range(model.neq)
        if model.eq_type[i] == mujoco.mjtEq.mjEQ_JOINT
        and model.eq_obj2id[i] == master_id
    ]

    if len(mimic_constraints) != 5:
        raise ValueError("Expected five gripper mimic constraints")

    min_distance = np.inf
    worst_configuration = None
    worst_pair = None

    clearance_curve = []
    pairwise_minima = {}
    distance_limit = 0.5

    for q in np.linspace(0.0, 0.7929, samples):

        data.qpos[master_adr] = q

        # Apply the gripper mimic constraints.
        for i in mimic_constraints:

            joint_id = model.eq_obj1id[i]
            adr = model.jnt_qposadr[joint_id]
            coefficients = model.eq_data[i, :5]

            delta = q - model.qpos0[master_adr]
            data.qpos[adr] = model.qpos0[adr] + np.polynomial.polynomial.polyval(delta, coefficients)

        mujoco.mj_forward(model, data)

        local_minimum = np.inf

        for camera_id in camera_geom_ids:
            for gripper_id in gripper_geom_ids:

                distance = mujoco.mj_geomDistance(
                    model, data, camera_id, gripper_id, distance_limit, None
                )

                if not np.isfinite(distance):
                    raise RuntimeError("Non-finite geometry distance")

                pair = f"{camera_id}-{gripper_id}"

                pairwise_minima[pair] = min(
                    pairwise_minima.get(pair, np.inf), distance
                )

                local_minimum = min(local_minimum, distance)

                if distance < min_distance:
                    min_distance = distance
                    worst_configuration = float(q)
                    worst_pair = [camera_id, gripper_id]

        clearance_curve.append([float(q), float(local_minimum)])

    return {
        "mujoco_version": mujoco.__version__,
        "configurations_tested": samples,
        "geometry_pairs_tested": len(camera_geom_ids) * len(gripper_geom_ids),
        "total_distance_queries": samples * len(camera_geom_ids) * len(gripper_geom_ids),
        "camera_geom_ids": camera_geom_ids,
        "gripper_geom_ids": gripper_geom_ids,
        "minimum_clearance_m": float(min_distance),
        "minimum_clearance_mm": float(min_distance * 1000),
        "worst_configuration_rad": worst_configuration,
        "worst_geom_pair": worst_pair,
        "distance_search_limit_m": distance_limit,
        "collision_free": bool(min_distance > 0.0),
        "clearance_threshold_m": 0.005,
        "clearance_check_passed": bool(min_distance >= 0.005),
        "pairwise_minimum_clearance_m": {
            k: float(v) for k, v in pairwise_minima.items()
        },
        "clearance_curve": clearance_curve,
    }


def main():

    parser = argparse.ArgumentParser(
        description="Validate wrist camera and gripper collision clearance."
    )

    parser.add_argument("--model", required=True, type=Path)
    parser.add_argument("--camera-geoms", nargs="+", type=int, required=True)
    parser.add_argument("--gripper-geoms", nargs="+", type=int, required=True)
    parser.add_argument("--samples", type=int, default=201)
    parser.add_argument("--output", type=Path, default=Path("outputs/evaluations/cameras/clearance.json"))

    args = parser.parse_args()

    if args.samples < 2:
        raise ValueError("At least two configurations are required")

    model = mujoco.MjModel.from_xml_path(str(args.model))
    data = mujoco.MjData(model)

    for geom_id in args.camera_geoms + args.gripper_geoms:

        if not 0 <= geom_id < model.ngeom:
            raise ValueError(f"Invalid geometry ID: {geom_id}")

        if model.geom_group[geom_id] != 0:
            raise ValueError(f"Geometry {geom_id} is not a collision geometry")

    if set(args.camera_geoms) & set(args.gripper_geoms):
        raise ValueError("Camera and gripper geometry sets overlap")

    initialize_robot(model, data)

    metrics = evaluate_clearance(
        model, data, args.camera_geoms, args.gripper_geoms, args.samples
    )

    metrics["model"] = str(args.model)

    summary = {
        k: v for k, v in metrics.items()
        if k != "clearance_curve"
    }

    print(json.dumps(summary, indent=2))

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(metrics, indent=2))

    print(f"\nSaved clearance report: {args.output}")

    if metrics["clearance_check_passed"]:
        print("Camera clearance validation: PASSED")
    else:
        print("Camera clearance validation: FAILED")

    raise SystemExit(0 if metrics["clearance_check_passed"] else 1)


if __name__ == "__main__":
    main()
