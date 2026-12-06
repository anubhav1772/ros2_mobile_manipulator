"""Measured-state distances and native witness derivatives; never rewrite live qpos."""
from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class DynamicClearance:
    pair: tuple
    margin: float
    distance: float
    capped: bool = False
    native_gradient: np.ndarray | None = None

    @property
    def gap(self):
        return self.distance - self.margin


def native_witness_gradient(mj, model, data, body_a, body_b, witnesses):
    a, b = map(lambda p: np.asarray(p, dtype=float), witnesses)
    delta = b-a
    length = np.linalg.norm(delta)
    if a.shape != (3,) or b.shape != (3,) or not np.isfinite(length) or length <= 1e-9:
        raise ValueError('Invalid positive separation witnesses')
    ja, jb = np.zeros((3, model.nv)), np.zeros((3, model.nv))
    if body_a != 0:
        mj.mj_jac(model, data, ja, None, a, int(body_a))
    if body_b != 0:
        mj.mj_jac(model, data, jb, None, b, int(body_b))
    return (delta/length) @ (jb-ja)


def sphere_cull(centers, pair_ids, radii, eligible, cutoff, padding=1e-8):
    """Skip only when a conservative lower bound exceeds the full query cutoff."""
    centers = np.asarray(centers, dtype=float)
    pair_ids = np.asarray(pair_ids, dtype=int)
    a, b = pair_ids.T
    delta = centers[a] - centers[b]
    lower = np.linalg.norm(delta, axis=1) - radii[a] - radii[b]
    return eligible[a] & eligible[b] & np.isfinite(lower) & (lower > cutoff + padding)


class DynamicDistanceOracle:
    def __init__(self, backend, policy, data, activation, broadphase=False, verify_broadphase=False):
        import mujoco
        self.mj, self.backend, self.model, self.data = mujoco, backend, backend.model, data
        self.decisions = tuple(policy.clearance_pairs(require_resolved=True))
        if not self.decisions or not np.isfinite(activation) or activation <= 0:
            raise ValueError('Missing protected pairs or invalid activation range')
        if backend.cutoff <= max(d.margin_m for d in self.decisions)+activation:
            raise ValueError('Cutoff must exceed maximum margin plus activation range')
        self.activation = activation
        self.broadphase = bool(broadphase or verify_broadphase)
        self.verify_broadphase = bool(verify_broadphase)
        self.pair_ids = np.asarray([[backend.geometry_ids[k] for k in d.pair] for d in self.decisions], dtype=int)
        self.body_ids = self.model.geom_bodyid[self.pair_ids].copy()
        self.stats = dict(sample_calls=0, pair_requests=0, exact_queries=0, sphere_skips=0, cache_hits=0, verification_queries=0)
        self._cache_data = None
        self._cache_pose = None
        self._cache_results = None
        if self.broadphase:
            types = [int(getattr(mujoco.mjtGeom, 'mjGEOM_' + name)) for name in ('SPHERE', 'CAPSULE', 'ELLIPSOID', 'CYLINDER', 'BOX', 'MESH')]
            self.radii = np.asarray(self.model.geom_rbound, dtype=float).copy()
            self.eligible = np.isin(self.model.geom_type, types) & np.isfinite(self.radii) & (self.radii > 0.)

    def _distances(self, data):
        self.stats['sample_calls'] += 1
        self.stats['pair_requests'] += len(self.decisions)
        if not self.broadphase:
            self.stats['exact_queries'] += len(self.decisions)
            return [self.backend.query(data, *d.pair) for d in self.decisions]
        # The immutable-model assumption is identical to the compiled geometry map.
        # Cache distances only, never Jacobians; world transforms are compared exactly.
        pose = (data.geom_xpos, data.geom_xmat)
        if self._cache_data is data and all(np.array_equal(a, b) for a, b in zip(pose, self._cache_pose)):
            self.stats['cache_hits'] += len(self.decisions)
            return self._cache_results
        from .collision_distance import DistanceResult
        mask = sphere_cull(data.geom_xpos, self.pair_ids, self.radii, self.eligible, self.backend.cutoff)
        results = []
        for decision, skip in zip(self.decisions, mask):
            if skip:
                if self.verify_broadphase:
                    reference = self.backend.query(data, *decision.pair)
                    self.stats['verification_queries'] += 1
                    if not reference.capped:
                        raise RuntimeError(f'Broad-phase disagreement for {decision.pair}: {reference.distance}')
                self.stats['sphere_skips'] += 1
                results.append(DistanceResult(self.backend.cutoff, True, None))
            else:
                self.stats['exact_queries'] += 1
                results.append(self.backend.query(data, *decision.pair))
        self._cache_data = data
        self._cache_pose = tuple(a.copy() for a in pose)
        self._cache_results = results
        return results

    def sample(self, gradients=False, data=None):
        # Caller refreshes kinematics. Scratch data permitted for FD, no live mutation.
        data = self.data if data is None else data
        rows = []
        for decision, r, (ba, bb) in zip(self.decisions, self._distances(data), self.body_ids):
            g = None
            if gradients and not r.capped and r.distance-decision.margin_m <= self.activation and r.witnesses is not None:
                g = native_witness_gradient(self.mj,self.model,data,ba,bb,r.witnesses)
            rows.append(DynamicClearance(decision.pair,decision.margin_m,r.distance,r.capped,g))
        return rows

    def finite_difference(self, B, eps=1e-6, max_pairs=12, tol=1e-4):
        """Local smooth-witness check. Nonsmooth feature switches reported separately."""
        mj,model = self.mj,self.model
        candidates = [r for r in self.sample(True) if r.native_gradient is not None and np.linalg.norm(r.native_gradient@B)>1e-4]
        candidates = sorted(candidates,key=lambda r: r.gap)[:max_pairs]
        probe = mj.MjData(model)
        checked = nonsmooth = failed = 0
        peak = 0.
        for r in candidates:
            for j in range(B.shape[1]):
                vals=[]
                for s in (-1.,1.):
                    probe.qpos[:] = self.data.qpos
                    mj.mj_integratePos(model,probe.qpos,B[:,j],s*eps)
                    mj.mj_forward(model,probe)
                    vals.append(self.backend.query(probe,*r.pair))
                if any(v.capped or v.witnesses is None for v in vals):
                    nonsmooth+=1; continue
                left=(r.distance-vals[0].distance)/eps
                right=(vals[1].distance-r.distance)/eps
                if abs(left-right)>5*tol:
                    nonsmooth+=1; continue
                error=abs((left+right)/2-(r.native_gradient@B)[j])
                peak=max(peak,float(error)); checked+=1; failed+=int(error>tol)
        return dict(checked=checked,nonsmooth=nonsmooth,failed=failed,max_error=peak,passed=checked>0 and failed==0)
