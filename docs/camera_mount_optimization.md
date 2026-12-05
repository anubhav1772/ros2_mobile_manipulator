# Wrist camera mount design search

The current wrist camera housing is attached to `ur_arm_wrist_3_link`. The 25 x 25 x 40 mm bracket has a minimum sampled wrist-2 clearance of -3.101 mm, and the best sampled clearance is only 1.418 mm. This is a design problem in the simplified collision model, not evidence of a measured hardware interference.

## Scope and model

The initial design family is a **rigid translation of both the bracket and camera in the wrist-3 link frame**, keeping their relative transform, orientation, dimensions and mass unchanged. The canonical candidate changes only `mounts.wrist_d435i.xyz` in `ridgeback_ur5_description/urdf/sensors/d435i.json`. The original assets and configuration are not modified. The temporary compiled geom positions change in memory; no camera images, inertial properties or visual geometry are updated during the search. No dynamics stepping is performed. Explicit `mj_geomDistance` queries are used regardless of native contact filtering.

A bracket seating check is necessary: moving the camera away while leaving its support detached is not an acceptable design. The search uses the bracket–wrist3 signed distance in [-15, -2] mm as a **seating proxy**, not a proof of mechanical attachment, contact area, fastener feasibility or strength. The baseline overlap is about 9 mm. The intended bracket–camera assembly clearance must remain unchanged. Other wrist-mounted same-body clearances must not fall below their baseline value (up to the 20 mm target) or penetrate. These checks do not approve any ACM exemption.

The primary objective is to maximize the sampled minimum bracket–wrist2 clearance over the full q6 range. A candidate must meet the existing 20 mm target, pass fixed/seating/home checks, and introduce no new penetration or clearance-margin violation events among the other checked wrist pairs relative to the baseline at the same sampled configurations. Existing unsafe samples can remain or worsen; the report counts worsened existing penetrations and lists affected pairs. Capped distances represent lower bounds. This is a discrete screening search, not a proof of optimality or continuous safety.

## Execution

From the repository root, after the collision distance validation:

```bash
python -m unittest discover -s tests -p test_camera_mount_optimization.py -v
URDF=assets/ridgeback_ur5_perception/portable/ridgeback_ur5.urdf
DRIVE=assets/ridgeback_ur5_actuated/portable
EVAL=outputs/evaluations/whole_body
CONFIG=ridgeback_ur5_description/urdf/sensors/d435i.json
python -m scripts.whole_body.optimize_camera_mount \
    --urdf "$URDF" --physics "$DRIVE/ridgeback_ur5_physics.xml" \
    --visual "$DRIVE/ridgeback_ur5.xml" --config "$CONFIG" \
    --previous "$EVAL/collision_distance.json" \
    --output "$EVAL/camera_mount_optimization.json"
```

Default search: 10 mm Cartesian increments within a 30 mm Euclidean radius, 73 coarse q6 samples, up to five finalists, 721 fine q6 samples, 31 x 31 q5/q6 grid and 201 gripper samples. The other arm joints and base stay at home. The q6 sweep spans the compiled joint range; the grid spans one physical revolution per wrist joint within its limits. Run with `--step-mm 5 --radius-mm 30 --shortlist 10 --output "$EVAL/camera_mount_refined.json"` for a denser search if needed. This remains a bounded translation-only design family. A no-solution result does not establish that all possible mounts are infeasible.

The report records the baseline, all screening results, finalist measurements, source SHA256 hashes and selected candidate (null if none). A separate `*.candidate.json` configuration is written only when a candidate passes the sampled checks. The selection favors compactness among passing finalists; it is not the globally minimum displacement design. Choose a new output name when rerunning a search that already produced a candidate. Source file hashes aid reproducibility but do not include referenced mesh files.

## Before adopting any candidate

Do not replace `d435i.json` yet. Review the candidate including the seating proxy and any existing unsafe pose worsening. Inspect the actual bracket and fastener geometry, visual camera placement and field of view. Regenerate candidate assets in a separate directory through the canonical Xacro/export/conversion/actuator pipeline, then repeat collision inventory, full wrist and gripper sweeps, cross-model distance and camera extrinsic checks, camera FOV, arm/gripper dynamics, Mecanum and whole-body kinematics validation. Do not use a temporary in-memory model for dynamics or rendering. If the rigid translation family cannot meet clearance requirements, investigate a different bracket geometry (e.g. offset or dog-leg design) without shrinking geometry to conceal interference.

Physical hardware and continuous trajectory safety are not validated by the search. All mechanical review pairs remain unresolved until the subsequent ACM review.
