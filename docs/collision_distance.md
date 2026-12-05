# Collision-distance characterization

This module consumes the existing URDF/MJCF collision audit and resolves each audited geometry identifier to a compiled MuJoCo geometry by body, shape, name and masks. It never uses visual-only meshes for distance checks. It checks all 465 pairs, including the 34 filtered sensor pairs, fixed/mechanical review pairs and intended wheel-floor contacts. It does not change native collision filters or assets.

## Distance semantics

`mj_geomDistance(model, data, geom1, geom2, cutoff, fromto)` returns signed separation in metres using MuJoCo's collision shapes (convex collision representations for mesh geoms). Native CCD is required. A value equal to the cutoff is **a lower bound**, not an exact separation; no witnesses are exposed. Positive uncapped witnesses are checked against the segment length. Touching or penetrating pairs do not expose witnesses for gradient use. The caller must refresh `data` via `mj_forward` after changing configuration. This backend is not yet a distance-Jacobian implementation.

A negative distance indicates estimated penetration; the report counts penetrations below `-contact_tolerance` (default 10 micrometres). Margins are provisional: 10 mm general, 20 mm sensor, 30 mm environment, using the maximum applicable margin. Review pairs have no approved margin, not an implicit permission to collide. Only wheel-floor is currently allowed. The audit is rerun from the input assets to avoid using stale reports.

## Run from repository root

```bash
python -m unittest discover -s tests -p test_collision_distance.py -v
URDF=assets/ridgeback_ur5_perception/portable/ridgeback_ur5.urdf
DRIVE=assets/ridgeback_ur5_actuated/portable
EVAL=outputs/evaluations/whole_body
python -m scripts.whole_body.validate_collision_distance \
    --urdf "$URDF" \
    --physics "$DRIVE/ridgeback_ur5_physics.xml" \
    --visual "$DRIVE/ridgeback_ur5.xml" \
    --samples 100 --gripper-samples 201 \
    --output "$EVAL/collision_distance.json"
```

Use the existing MuJoCo environment with native CCD enabled. The native synthetic test must pass (not skip) locally. The validator initializes the established runtime home pose, then samples the gripper at home from 0 to 0.8 rad (bounded by compiled joint limits), and draws 100 reproducible full-range arm/gripper configurations (seed 42). The gripper mimic hinges are synchronized using the model's five linear equality constraints. Random samples are deliberately not guaranteed collision-free. No `mj_step` calls are made. Base pose, rocker and wheel angles are held at initialization; no obstacle scene is introduced.

## Interpret the JSON

- `physics` and `visual` hold pair-level results for home, gripper sweep and random poses, including minimum measured distance or cutoff lower bound, cap status, configuration at the minimum, penetration and margin-violation counts.
- `closest_wrist_camera_pairs`, `closest_filtered_sensor_pairs`, `closest_checked_pairs` and `closest_review_pairs` highlight the smallest observed clearances. All pairs remain available in `pairs`, including fixed sensor/mount interfaces.
- `native_disagreements` lists sign discrepancies between explicit queries and native contact events for eligible pairs or observed native penetrations. Lack of native contact for a filtered pair is not a discrepancy. Such discrepancies require review; the two methods can differ numerically, including because contact algorithms and tolerances differ.
- `comparison` compares capped values for every evaluated pair and pose across the two variants. Tiny classification differences at the cap are tolerated within `--compare-tolerance` (default 10 micrometres). The query validation flag requires model consistency and no recorded native sign discrepancies. Neither flag implies safe poses; margin violations and unresolved review pairs must be reviewed separately.

The validator exits nonzero on model inconsistency or native sign disagreement and still saves the report for diagnosis. The report always sets `planning_safety_validated` to false. The next stage is review of intended mechanical overlaps, construction of an allowed collision matrix and validation of distance Jacobians at smooth, positive, uncapped separations. Do not command arbitrary Cartesian trajectories based on these samples alone. The model lacks unmodelled hardware/cables, continuous swept-volume checks and calibrated safety margins.

Reference: MuJoCo API `mj_geomDistance` and computation documentation (native CCD).
