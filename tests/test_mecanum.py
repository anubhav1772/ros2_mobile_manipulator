"""Simulator-independent checks; run from repository root with unittest."""
import sys
import unittest
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from scripts.mecanum.kinematics import MecanumKinematics, WHEEL_NAMES
from scripts.mecanum.add_actuators import generate
from scripts.mecanum.odometry import MecanumOdometry, integrate_se2, wrap_angle


class TestMecanum(unittest.TestCase):
    def setUp(self):
        self.kin = MecanumKinematics()

    def test_axis_signs(self):
        for twist, signs in [([1,0,0], [1,1,1,1]), ([0,1,0], [-1,1,1,-1]), ([0,0,1], [-1,1,-1,1])]:
            np.testing.assert_array_equal(np.sign(self.kin.inverse(twist)), signs)

    def test_roundtrip(self):
        rng = np.random.default_rng(42)
        for twist in rng.normal(size=(100,3)):
            np.testing.assert_allclose(self.kin.forward(self.kin.inverse(twist)), twist, atol=1e-12)

    def test_speed_limit(self):
        twist = np.array([1., .5, .3])
        w = self.kin.inverse(twist, 4.)
        self.assertAlmostEqual(np.max(np.abs(w)), 4.)
        np.testing.assert_allclose(self.kin.forward(w), twist * 4./np.max(np.abs(self.kin.inverse(twist))))

    def test_inconsistent_wheels(self):
        w = np.array([1.,1.,-1.,-1.])
        np.testing.assert_allclose(self.kin.forward(w), 0., atol=1e-12)
        np.testing.assert_allclose(self.kin.residual(w), w, atol=1e-12)

    def test_straight_and_lateral(self):
        np.testing.assert_allclose(integrate_se2([0,0,0], [1,0,0]), [1,0,0], atol=1e-12)
        np.testing.assert_allclose(integrate_se2([0,0,np.pi/2], [0,1,0]), [-1,0,np.pi/2], atol=1e-12)

    def test_circle(self):
        odom = MecanumOdometry(self.kin)
        delta = self.kin.inverse([1,0,1])*.01
        for i in range(100):
            pose, twist = odom.update((i+1)*delta, .01)
        np.testing.assert_allclose(pose, [np.sin(1),1-np.cos(1),1], atol=1e-12)
        np.testing.assert_allclose(twist, [1,0,1], atol=1e-12)

    def test_reset_and_wrap(self):
        odom = MecanumOdometry(self.kin)
        odom.reset([3,4,5,6], [2,3,np.pi-.1])
        pose, _ = odom.update(np.array([3,4,5,6])+self.kin.inverse([0,0,.2]), .5)
        np.testing.assert_allclose(pose, [2,3,wrap_angle(np.pi+.1)], atol=1e-12)
        with self.assertRaises(ValueError):
            odom.update([1,2,3,4], 0.)

    def test_model_generation(self):
        with tempfile.TemporaryDirectory() as temp:
            base = Path(temp)/'baseline'
            base.mkdir()
            (base/'mesh.stl').write_text('fixture')
            root = ET.Element('mujoco')
            ET.SubElement(root, 'compiler')
            assets = ET.SubElement(root, 'asset')
            ET.SubElement(assets, 'mesh', file='mesh.stl')
            world = ET.SubElement(root, 'worldbody')
            ET.SubElement(world, 'geom', name='floor')
            act = ET.SubElement(root, 'actuator')
            for i in range(7): ET.SubElement(act, 'motor', name=f'm{i}')
            for name in WHEEL_NAMES:
                body = ET.SubElement(world, 'body', name=name+'_link')
                ET.SubElement(body, 'joint', name=name, axis='0 1 0')
                ET.SubElement(body, 'geom', type='cylinder', size='0.0759 0.0395')
            src = base/'model.xml'
            ET.ElementTree(root).write(src)
            original = src.read_bytes()
            out = Path(temp)/'derivative'/'model.xml'
            generate(src, out)
            result = ET.parse(out).getroot()
            self.assertEqual(src.read_bytes(), original)
            self.assertEqual(len(result.find('actuator')), 11)
            self.assertEqual(len(result.findall('contact/pair[@condim="1"]')), 4)
            self.assertEqual((out.parent/result.find('asset/mesh').get('file')).resolve(), base/'mesh.stl')

    def test_invalid(self):
        with self.assertRaises(ValueError): self.kin.inverse([1,2])
        with self.assertRaises(ValueError): self.kin.forward([1,2,3,np.nan])


if __name__ == '__main__': unittest.main()
