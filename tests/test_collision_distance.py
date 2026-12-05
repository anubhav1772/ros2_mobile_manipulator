"""Distance interpretation and deterministic sampling; native tests require MuJoCo."""
import importlib.util
from pathlib import Path
import tempfile
import unittest
import numpy as np
from scripts.whole_body.collision_distance import interpret_distance, clearance_margin, CollisionDistance
from scripts.whole_body.validate_collision_distance import make_cases


class TestCollisionDistance(unittest.TestCase):
    def test_capped_is_not_exact(self):
        r = interpret_distance(.1, np.zeros(6), .1)
        self.assertTrue(r.capped)
        self.assertEqual(r.distance, .1)
        self.assertIsNone(r.witnesses)

    def test_positive_witnesses(self):
        r = interpret_distance(.025, [1, 2, 3, 1.025, 2, 3], .1)
        self.assertFalse(r.capped)
        self.assertAlmostEqual(r.distance, .025)
        self.assertEqual(r.witnesses[0], (1., 2., 3.))

    def test_penetration_and_touch(self):
        for d in (-.02, 0.):
            r = interpret_distance(d, np.zeros(6), .1)
            self.assertFalse(r.capped)
            self.assertEqual(r.distance, d)
            self.assertIsNone(r.witnesses)

    def test_invalid_query_result(self):
        for d, points, cutoff in [(np.nan, np.zeros(6), .1), (.2, np.zeros(6), .1), (.01, np.zeros(6), .1), (.01, [1, 2], .1), (0., np.zeros(6), 0.)]:
            with self.subTest(d=d, cutoff=cutoff), self.assertRaises(ValueError):
                interpret_distance(d, points, cutoff)

    def test_margins(self):
        for policy, cats, expected in [('check_clearance', ['arm', 'chassis'], .01), ('check_sensor_clearance', ['arm', 'wrist_camera'], .02), ('check_sensor_clearance', ['wrist_camera', 'environment'], .03), ('review_mechanical_pair', ['gripper'], None), ('review_fixed_clearance', ['wrist_camera', 'arm'], None), ('allow_wheel_floor', ['wheel', 'environment'], None)]:
            self.assertEqual(clearance_margin(dict(policy=policy, categories=cats)), expected)

    def test_cases(self):
        home = np.array([0., -1.57, 0., -1.57, 0., 0., .7929])
        args = (home, np.full(6, -1.), np.ones(6), (0., .8), 10, 5, 42)
        a, b = make_cases(*args), make_cases(*args)
        self.assertEqual(len(a), 16)
        np.testing.assert_allclose(a[0][2], home)
        self.assertEqual(a[1][2][-1], 0.)
        self.assertEqual(a[5][2][-1], .8)
        for x, y in zip(a, b):
            np.testing.assert_array_equal(x[2], y[2])
        self.assertTrue(all(np.max(np.abs(c[2][:6])) <= 1. for c in a[6:]))


@unittest.skipUnless(importlib.util.find_spec('mujoco'), 'MuJoCo unavailable')
class TestNativeDistance(unittest.TestCase):
    def test_filtered_pairs_and_compiled_mapping(self):
        import mujoco
        # Pair A/B shares a body; A/C are parent/child. All three are disabled by masks.
        xml = '''<mujoco><worldbody><body name="parent"><freejoint/>
        <geom name="a" type="sphere" size=".05" pos="0 0 0" contype="0" conaffinity="0"/>
        <geom name="b" type="sphere" size=".05" pos=".13 0 0" contype="0" conaffinity="0"/>
        <body name="child" pos="0 .08 0"><joint name="slide" type="slide" axis="0 1 0"/>
        <geom name="c" type="sphere" size=".05" contype="0" conaffinity="0"/>
        </body></body></worldbody></mujoco>'''
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'fixture.xml'
            path.write_text(xml)
            model = mujoco.MjModel.from_xml_path(str(path))
            data = mujoco.MjData(model)
            mujoco.mj_forward(model, data)
            inventory = dict(geometries=[dict(id=n, name=n, body=b, type='sphere', shape=(.05,), group=0, contype=0, conaffinity=0) for n, b in [('a', 'parent'), ('b', 'parent'), ('c', 'child')]], pairs=[dict(geom_a='a', geom_b='b'), dict(geom_a='a', geom_b='c')])
            backend = CollisionDistance(model, path, inventory, .1)
            self.assertEqual(data.ncon, 0)
            r = backend.query(data, 'a', 'b')
            self.assertAlmostEqual(r.distance, .03, places=6)
            self.assertFalse(r.capped)
            self.assertAlmostEqual(backend.query(data, 'a', 'c').distance, -.02, places=6)
            data.joint('slide').qpos[0] = .3
            mujoco.mj_forward(model, data)
            r = backend.query(data, 'a', 'c')
            self.assertTrue(r.capped)
            self.assertIsNone(r.witnesses)


if __name__ == '__main__':
    unittest.main()
