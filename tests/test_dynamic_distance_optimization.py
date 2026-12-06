import importlib.util
import sys
import unittest
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
from scripts.whole_body.dynamic_distance_jacobian import DynamicDistanceOracle, sphere_cull


class TestDistanceOptimization(unittest.TestCase):
    def test_far_near_boundary_and_unsupported(self):
        centers = np.array([[0., 0., 0.], [1., 0., 0.], [.35, 0., 0.], [.34, 0., 0.], [20., 0., 0.]])
        pairs = np.array([[0, 1], [0, 2], [0, 3], [0, 4]])
        np.testing.assert_array_equal(sphere_cull(centers, pairs, np.full(5, .1), np.array([True, True, True, True, False]), .15), [True, False, False, False])

    def test_nonfinite_never_skipped(self):
        self.assertFalse(sphere_cull(np.array([[0., 0., 0.], [np.nan, 0., 0.]]), np.array([[0, 1]]), np.ones(2), np.ones(2, dtype=bool), .15)[0])

    def make_oracle(self, verify=False, incorrect=False):
        geom_types = SimpleNamespace(**{'mjGEOM_'+name: i for i, name in enumerate(('SPHERE', 'CAPSULE', 'ELLIPSOID', 'CYLINDER', 'BOX', 'MESH'))})
        model = SimpleNamespace(geom_bodyid=np.array([1, 2, 3]), geom_type=np.array([0, 0, 0]), geom_rbound=np.full(3, .1), nv=9)
        data = SimpleNamespace(geom_xpos=np.array([[0., 0., 0.], [1., 0., 0.], [.25, 0., 0.]]), geom_xmat=np.tile(np.eye(3).ravel(), (3, 1)))
        decisions = [SimpleNamespace(pair=('a', 'b'), margin_m=.01), SimpleNamespace(pair=('a', 'c'), margin_m=.01)]
        policy = SimpleNamespace(clearance_pairs=lambda require_resolved: decisions)
        def result(d, capped, witnesses): return SimpleNamespace(distance=d, capped=capped, witnesses=witnesses)
        ids = {'a': 0, 'b': 1, 'c': 2}
        def query(state, a, b):
            d = np.linalg.norm(state.geom_xpos[ids[a]] - state.geom_xpos[ids[b]]) - .2
            if incorrect and b == 'b': d = .05
            return result(min(d, .15), d >= .15, None)
        backend = SimpleNamespace(model=model, geometry_ids=ids, cutoff=.15, query=query)
        modules = {'mujoco': SimpleNamespace(mjtGeom=geom_types), 'scripts.whole_body.collision_distance': SimpleNamespace(DistanceResult=result)}
        with patch.dict(sys.modules, modules):
            oracle = DynamicDistanceOracle(backend, policy, data, .065, True, verify)
        return oracle, data, modules

    def test_cache_and_pose_invalidation(self):
        oracle, data, modules = self.make_oracle()
        with patch.dict(sys.modules, modules):
            rows = oracle.sample()
            self.assertTrue(rows[0].capped)
            self.assertAlmostEqual(rows[1].distance, .05)
            self.assertEqual(oracle.stats['exact_queries'], 1)
            oracle.sample()
            self.assertEqual(oracle.stats['cache_hits'], 2)
            data.geom_xpos[1, 0] = .3
            self.assertFalse(oracle.sample()[0].capped)
            self.assertEqual(oracle.stats['exact_queries'], 3)
            data.geom_xmat[0, 0] = .999
            oracle.sample()
            self.assertEqual(oracle.stats['exact_queries'], 5)
        self.assertEqual(oracle.stats['pair_requests'], oracle.stats['exact_queries'] + oracle.stats['sphere_skips'] + oracle.stats['cache_hits'])

    def test_verify_rejects_disagreement(self):
        oracle, _, modules = self.make_oracle(verify=True, incorrect=True)
        with patch.dict(sys.modules, modules), self.assertRaisesRegex(RuntimeError, 'Broad-phase disagreement'):
            oracle.sample()

    def test_verify_counts_reference_queries(self):
        oracle, _, modules = self.make_oracle(verify=True)
        with patch.dict(sys.modules, modules): oracle.sample()
        self.assertEqual(oracle.stats['verification_queries'], 1)

    @unittest.skipUnless(importlib.util.find_spec('mujoco'), 'MuJoCo unavailable')
    def test_native_sphere_filter(self):
        import mujoco
        model = mujoco.MjModel.from_xml_string('<mujoco><worldbody><geom name="a" type="sphere" size=".1"/><body pos="1 0 0"><freejoint/><geom name="b" type="box" size=".1 .1 .1" mass="1"/></body></worldbody></mujoco>')
        data = mujoco.MjData(model); mujoco.mj_forward(model, data)
        pairs = np.array([[0, 1]])
        for x in np.linspace(.21, 1., 20):
            data.qpos[0] = x; mujoco.mj_forward(model, data)
            skip = sphere_cull(data.geom_xpos, pairs, model.geom_rbound, np.ones(2, dtype=bool), .15)[0]
            if skip:
                d = mujoco.mj_geomDistance(model, data, 0, 1, .15, np.zeros(6))
                self.assertGreaterEqual(d, .15)


if __name__ == '__main__': unittest.main()
