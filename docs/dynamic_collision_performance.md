# Dynamic collision distance optimization (experimental)

The existing exhaustive path remains the default. `--broadphase` enables
vectorized bounding-sphere rejection and same-pose distance reuse in the
collision validator. `--verify-broadphase` additionally queries every rejected
pair at its current pose and fails on disagreement with the existing capped
native distance result. Use verification first, then benchmark without it.
No changes to the calibrated controller configuration, policy margins,
activation distance, monitoring period, QP objectives or stopping logic.

For finite supported rigid shapes, `||c_a-c_b||-r_a-r_b` is a lower bound on
separation. A pair is skipped only if the lower bound exceeds the entire
native cutoff plus a numerical pad of 1e-8 m. Planes, unsupported types and
invalid bounding radii are not filtered. The returned value is the same cutoff
lower bound as an exhaustive capped query, not an estimated exact distance.
The immutable compiled geometry assumption is required; rebuild the oracle if
model geometry changes. Cache hits require the same MjData object and exactly
equal world geometry positions and rotations. Jacobians are always computed
from the current state, not cached. Caller must refresh native kinematics.

`distance_query_stats` counts only oracle sample calls (FD perturbation queries
are excluded). `pair_requests = exact_queries + sphere_skips + cache_hits`.
In verification mode `verification_queries` is extra native work, not included
in `exact_queries`. Compare sampled clearance, task result, stop reason,
tracking envelope, active rows, and latency against the calibrated exhaustive
run. The new path is optional until native equivalence is demonstrated.
No claim of speedup or 50 Hz wall-clock performance is made before benchmarking.
