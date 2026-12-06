import importlib.util
from types import SimpleNamespace
import unittest
import numpy as np
from scripts.whole_body.distance_jacobian import DistanceJacobian, PlanarVelocityMap, witness_gradient
from scripts.whole_body.validate_distance_jacobian import compare_gradient, difference, perturbations


class TestWitnessGradient(unittest.TestCase):
    def test_relative_velocity_and_pair_reversal(self):
        a, b = [0., 0., 0.], [2., 0., 0.]
        ja, jb = np.zeros((3, 9)), np.zeros((3, 9))
        ja[0, 0], jb[0, 3] = 1., 2.
        expected = np.zeros(9)
        expected[0], expected[3] = -1., 2.
        np.testing.assert_allclose(witness_gradient(a, b, ja, jb), expected)
        np.testing.assert_allclose(witness_gradient(b, a, jb, ja), expected)

    def test_common_rigid_motion(self):
        a, b = np.array([1., 2., 3.]), np.array([4., 5., 6.])
        ja, jb = np.zeros((3, 9)), np.zeros((3, 9))
        ja[:, :3] = jb[:, :3] = np.eye(3)
        ja[:, 3], jb[:, 3] = np.cross([0., 0., 1.], a), np.cross([0., 0., 1.], b)
        np.testing.assert_allclose(witness_gradient(a, b, ja, jb), 0., atol=1e-14)

    def test_bad_inputs(self):
        j = np.zeros((3, 9))
        for a, b, ja, jb in [([0, 0, 0], [0, 0, 0], j, j), ([0, 0, 0], [1, 0, 0], j, j[:, :3]), ([np.nan, 0, 0], [1, 0, 0], j, j)]:
            with self.assertRaises(ValueError):
                witness_gradient(a, b, ja, jb)

    def test_unavailable_gradient(self):
        model = object()
        mapping = SimpleNamespace(model=model)
        for d, capped, expected in [(0.1, True, 'capped'), (0., False, 'nonpositive_or_no_witness'), (-0.01, False, 'nonpositive_or_no_witness')]:
            backend = SimpleNamespace(model=model, query=lambda *args: SimpleNamespace(distance=d, capped=capped, witnesses=None))
            result = DistanceJacobian(backend, mapping).query(None, 'a', 'b')
            self.assertIsNone(result.gradient)
            self.assertEqual(result.status, expected)

    def test_fd_classification(self):
        x = np.ones(9)
        stable = (x, x, x)
        self.assertEqual(compare_gradient(x, stable, stable, 1e-4, 5e-4)[0], 'passed')
        self.assertEqual(compare_gradient(x + 1., stable, stable, 1e-4, 5e-4)[0], 'failed')
        self.assertEqual(compare_gradient(x, stable, (x, x + 1., x - 1.), 1e-4, 5e-4)[0], 'unstable_fd')
        self.assertEqual(compare_gradient(x, None, stable, 1e-4, 5e-4)[0], 'invalid_stencil')


@unittest.skipUnless(importlib.util.find_spec('mujoco'), 'MuJoCo unavailable')
class TestNativeDistanceJacobian(unittest.TestCase):
    def test_planar_and_arm_derivatives(self):
        import mujoco
        from scripts.whole_body.collision_distance import interpret_distance
        # Six hinge DOFs, only j0 affects moving sphere; fixed world obstacle.
        joints = ''.join(f'<body name="dummy{i}" pos="0 0 {i + 1}"><joint name="j{i}" axis="0 0 1"/><geom size=".01" mass=".1"/></body>' for i in range(1, 6))
        xml = f'''<mujoco><worldbody><geom name="obstacle" type="sphere" size=".05" pos=".6 .4 0"/>
        <body name="root"><freejoint name="root_joint"/><geom name="base" size=".05" mass="1"/>
        <body name="arm" pos=".1 0 0"><joint name="j0" axis="0 0 1"/><geom name="moving" size=".05" pos=".2 0 0" mass="1"/></body>{joints}</body></worldbody></mujoco>'''
        model = mujoco.MjModel.from_xml_string(xml)
        data = mujoco.MjData(model)
        mapping = PlanarVelocityMap(model, [f'j{i}' for i in range(6)])
        ids = {name: model.geom(name).id for name in ('base', 'moving', 'obstacle')}
        def query(state, a, b):
            points = np.zeros(6)
            d = mujoco.mj_geomDistance(model, state, ids[a], ids[b], 2., points)
            return interpret_distance(d, points, 2.)
        backend = SimpleNamespace(model=model, geometry_ids=ids, query=query)
        jac = DistanceJacobian(backend, mapping)
        yaw = .7
        data.qpos[3:7] = [np.cos(yaw / 2), 0., 0., np.sin(yaw / 2)]
        data.qpos[mapping.arm_qpos[0]] = .3
        mujoco.mj_forward(model, data)
        B = mapping.matrix(data)
        states = perturbations(model, data, B, 1e-6)
        for a, b in [('base', 'moving'), ('moving', 'obstacle'), ('obstacle', 'moving')]:
            result = jac.query(data, a, b)
            fd = difference(backend, states, a, b, result.distance, 1e-6)
            np.testing.assert_allclose(result.gradient, fd[0], atol=1e-6)
        np.testing.assert_allclose(jac.query(data, 'base', 'moving').gradient[:3], 0., atol=1e-10)
        self.assertGreater(np.linalg.norm(jac.query(data, 'moving', 'obstacle').gradient[:2]), .9)


if __name__ == '__main__':
    unittest.main()
