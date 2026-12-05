# Targeted wrist clearance investigation

This tool reuses the audited geometry IDs and native CCD distance backend. Run after a successful `validate_collision_distance` report. It checks the home distances again to catch changed geometry/state, then varies q5 and q6 with all other configuration coordinates fixed at the runtime home (including gripper). No `mj_step`, assets, collision filters or ACM changes. The individual sweeps cover the intersected URDF/MJCF limits; the combined grid covers one revolution in total per joint (home ±π), clipped by limits. Use an odd grid count, initially 91, or 181 for refinement. Capped distances are lower bounds, not exact distances.

```bash
python -m scripts.whole_body.validate_wrist_clearance --urdf "$URDF" --physics "$DRIVE/ridgeback_ur5_physics.xml" --visual "$DRIVE/ridgeback_ur5.xml" --previous "$EVAL/collision_distance.json" --output "$EVAL/wrist_clearance.json"
```

Outputs: JSON with per-pair extrema, counts and primary bracket/wrist2 sampled intervals; compressed NPZ with angles, distances, caps and pair keys; review CSV with every previously unresolved mechanical/fixed pair, distances, native filters, and empty justification fields. No pair is automatically allowed. The sweep checks wrist sensor pairs only, not all collisions, at one gripper opening and on the physics model only. Sampled feasible angles are not guaranteed continuous safe intervals. Mechanical overlap can arise from approximate collision meshes and needs individual evidence before an exemption. If the margin is infeasible, investigate mounting geometry and wrist limits before changing the margin.
