# Simulator-independent collision policy (V2)

`configs/collision_policy.yaml` is JSON-compatible YAML (no additional dependency required). It uses URDF source geometry IDs (`link:index`, or `world:floor`), not MuJoCo body IDs or compiled geom indices. The policy is independent of ROS, SRDF and simulator contact filtering. The first validator uses existing MuJoCo distance reports; Isaac Lab and Gazebo adapters are future work.

## Semantics

| Category | Planning treatment | Physics treatment |
|---|---|---|
| clearance | Require signed distance >= pair margin | Unchanged; monitor gaps independently of native filters |
| mechanical_overlap | Reviewed exemption from planning clearance | Unchanged; not permission to disable arbitrary physics contacts |
| functional_contact | Not a clearance obstacle; contact task handles gap, force and friction | Preserve native support and traction |
| unresolved | Blocks controller readiness | Unchanged |

A proposed exemption is not active. All 29 home-overlap proposals come from the V2 review log; their reasons describe candidate mechanical interfaces, not verified hardware geometry. Some are moving joints, requiring inspection through motion. Do not automatically approve from penetration alone or from a native collision filter. For fixed non-interface camera pairs the policy applies 5 mm clearance directly; other unresolved fixed and mechanical pairs require explicit review. All 113 original audit review pairs are exported, including those assigned active clearance. For future functional contacts (e.g. a target object) extend the geometry inventory and policy schema intentionally; the present implementation allows only wheel-floor functional contact.

Default margins (metres): self 0.010, sensor 0.020, environment 0.030 (maximum applicable margin wins), non-interface fixed camera 0.005. Two exact pair overrides: wrist2/bracket 0.005, chassis/floor 0.020. All provisional simulation requirements; not certified hardware clearances.

## Run

```bash
python -m unittest discover -s tests -p test_collision_policy.py -v
BASE=assets/ridgeback_ur5_perception_v2/portable
DRIVE=assets/ridgeback_ur5_actuated_v2/portable
EVAL=outputs/evaluations/mount_v2
python -m scripts.whole_body.validate_collision_policy \
    --urdf "$BASE/ridgeback_ur5.urdf" \
    --physics "$DRIVE/ridgeback_ur5_physics.xml" \
    --visual "$DRIVE/ridgeback_ur5.xml" \
    --distance "$EVAL/collision_distance.json" \
    --policy configs/collision_policy.yaml \
    --output "$EVAL/collision_policy.json"
```

The validator recomputes the static audit and verifies exact pair coverage and metadata, model paths, saved query validity and cross-model minima. It does not rerun physics or distances. Input files and report SHA256 hashes are recorded at validation time; because the earlier distance report has no source hashes, it cannot cryptographically establish that the saved distances were computed with the current files. Regenerate the distance report whenever source geometry changes. Mesh files are not hashed by this utility. Use a fresh output filename on subsequent runs.

`collision_policy.json` contains all decisions and pairwise sampled minimum distances with statuses. `collision_policy.review.csv` contains all original fixed/mechanical pairs, proposed reasons and per-experiment minima. Capped distances are lower bounds, not exact distances. Per-pair minima can determine whether that pair passed all sampled poses, but cannot determine how many *unique* poses passed the revised entire policy. Random configuration collisions are expected, so they are not readiness gates. Home and gripper checks refer only to these existing discrete kinematic experiments. No continuous trajectory or hardware safety is established.

## Review workflow

Inspect the CSV. In the config, verify the exact pair, adjust reason to document evidence, and set `status` to `approved` with `reviewed_by` only when justified. For a pair currently absent from `review_decisions`, add a record with a concrete decision and reason. An approved clearance decision is not an exemption. Example (illustrative, not a preapproved decision):

```json
{
  "pair": ["ur_arm_forearm_link:0", "ur_arm_wrist_1_link:0"],
  "decision": "clearance",
  "margin_m": 0.005,
  "reason": "Example only: requires actual geometry review and justified margin.",
  "status": "proposed"
}
```

Use `mechanical_overlap` only for documented intended mechanical interfaces. Do not set `margin_m` on such an exemption. Active clearance and functional pairs cannot be turned into mechanical exemptions through this configuration. Existing native filter gaps remain explicitly checked. Future simulator-specific adapters must consider fixed-link fusion and actual collider-level filtering; no mapping to SRDF, USD or SDF is performed here.

A resolved policy with home and gripper margins satisfied is the prerequisite for the next controller stage. Use `--require-ready` in regression CI to fail if unresolved or active sampled home/gripper violations remain. The default command exits successfully on a valid characterization even when review is incomplete.

## Runtime interface

```python
policy = CollisionPolicy.load('configs/collision_policy.yaml', inventory['physics']['pairs'])
policy.require_resolved()  # raises until reviewed
for decision in policy.clearance_pairs():
    result = backend.query(data, *decision.pair)
    status = assess_distance(decision, result.distance, result.capped)
```

`clearance_pairs()` defaults to fail-closed; disabling the readiness guard is intended only for diagnostic use. This implementation is policy semantics and offline validation, not a GPU distance backend, a contact solver or a control safety layer.
