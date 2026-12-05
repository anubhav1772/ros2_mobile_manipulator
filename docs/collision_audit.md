# Collision geometry and pair audit

This read-only step inventories collision shapes and establishes candidate pairs before any IK trajectory is executed. It does not modify the URDF, MJCF, controller, or contact settings. The code uses only Python's standard library.

## Run

From the repository root:

```bash
python -m unittest discover -s tests -p test_collision_audit.py -v
URDF=assets/ridgeback_ur5_perception/portable/ridgeback_ur5.urdf
DRIVE=assets/ridgeback_ur5_actuated/portable
python -m scripts.whole_body.collision_audit \
    --urdf "$URDF" \
    --physics "$DRIVE/ridgeback_ur5_physics.xml" \
    --visual "$DRIVE/ridgeback_ur5.xml" \
    --output outputs/evaluations/whole_body/collision_audit.json
```

The current checked-in XML descriptions contain 30 robot collision shapes and a floor in each actuated MJCF. Visual-only shapes have group 1 and zero contact masks. The script associates each collision shape with its original URDF link using its fixed-link-fused body, primitive dimensions or mesh filename. Missing, ambiguous or extra robot geoms fail the inventory. The source XML pose signatures and body/frame hierarchy are compared across MJCF variants; the script does not independently reconstruct URDF-to-MJCF collision transforms. It assumes the current standalone converter output and does not support general MJCF defaults or includes. Mesh contents, compiled geometry and physical coverage are not verified.

## Planning policy versus physics filters

MuJoCo dynamic contact candidates are filtered by body relationships, explicit excludes and contact masks. Explicit geom pairs can bypass the usual dynamic filters. The script reports static eligibility, not a guarantee of a generated contact; compiled weld relationships, broadphase/narrowphase and runtime options must be checked separately. See [MuJoCo computation documentation](https://mujoco.readthedocs.io/en/stable/computation/).

| Policy | Meaning |
|---|---|
| `allow_wheel_floor` | Intended ground support; explicit normal-only contact pair is required in the current actuated model. |
| `check_sensor_clearance` | Sensor against a different body or environment, including adjacent bodies and filtered pairs. |
| `check_clearance` | Other potentially forbidden pairs, including arm against ground. |
| `review_mechanical_pair` | Adjacent mechanical geometry, gripper internals or wheel/chassis. Not an approved exclusion. |
| `review_fixed_clearance` | Shapes fused on the same body; relative pose is constant. Review fixed overlaps and mounting interfaces separately. |

In particular, check the wrist camera against wrist 2 and moving gripper components even if native parent filtering suppresses contacts. The two wrist camera collision boxes belong to the wrist 3 rigid body, while the front camera and LiDAR belong to the base rigid body. No blanket collision exclusion is granted to adjacent bodies, gripper internals or fixed sensor attachments. Only the intentional wheel-floor case is provisionally allowed.

The report lists `sensor_filter_gaps` where a protected moving-body pair is not eligible under the approximated native dynamic filter. A nonzero gap count is an audit finding, not evidence of penetration. `inventory_passed` concerns inventory and cross-model consistency only; `planning_safety_validated` is always false at this stage.

## Next step

Assign or resolve stable compiled geometry IDs, query signed separation directly (including filtered pairs), validate the nominal home pose and gripper range, and review intentional mechanical overlaps. Then sample arm configurations and construct an explicit reviewed allowed-collision policy. Use positive clearance margins and trajectory sampling before attempting constrained IK. MuJoCo mesh collision geometry uses convex approximations; sensor cables and other unmodelled parts remain outside this audit. No physical hardware clearance or collision-free execution is established.
