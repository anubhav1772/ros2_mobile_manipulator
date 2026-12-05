"""NumPy-only tests with a synthetic six-joint URDF; no MuJoCo required."""
import tempfile
import unittest
from pathlib import Path
import numpy as np
from scripts.whole_body.forward_kinematics import ARM_JOINTS, RobotKinematics, planar_transform
from scripts.whole_body.jacobian import arm_jacobian, whole_body_jacobian, finite_difference_jacobian


def fixture(spatial=False):
    links = ['base_link', 'mount'] + [f'link{i}' for i in range(5)] + ['ur_arm_wrist_3_link', 'ur_arm_ee_link']
    chunks = ['<robot name="fixture">'] + [f'<link name="{name}"/>' for name in links]
    chunks.append('<joint name="mount" type="fixed"><parent link="base_link"/><child link="mount"/><origin xyz="0 0 0.2"/></joint>')
    for i, name in enumerate(ARM_JOINTS):
        rpy = '0.3 -0.2 0.4' if spatial and i % 2 else '0 0 0'
        axis = ['0 0 1', '0 1 0', '1 0 0'][i % 3] if spatial else '0 0 1'
        chunks.append(f'<joint name="{name}" type="revolute"><parent link="{links[i+1]}"/><child link="{links[i+2]}"/><origin xyz="0.1 0 0" rpy="{rpy}"/><axis xyz="{axis}"/><limit lower="-3" upper="3" effort="10" velocity="2"/></joint>')
    chunks.append('<joint name="tcp" type="fixed"><parent link="ur_arm_wrist_3_link"/><child link="ur_arm_ee_link"/><origin xyz="0.16 0 0"/></joint></robot>')
    return ''.join(chunks)


class TestWholeBody(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.path = Path(self.tmp.name) / 'robot.urdf'
        self.path.write_text(fixture())
        self.robot = RobotKinematics(self.path)

    def test_zero_fk(self):
        T = self.robot.forward(np.zeros(6))
        np.testing.assert_allclose(T[:3, 3], [.76, 0, .2], atol=1e-12)
        np.testing.assert_allclose(T[:3, :3], np.eye(3), atol=1e-12)

    def test_rotated_fk(self):
        q = np.zeros(6)
        q[0] = np.pi / 2
        np.testing.assert_allclose(self.robot.forward(q)[:3, 3], [.1, .66, .2], atol=1e-12)

    def test_fixed_tcp(self):
        np.testing.assert_allclose(self.robot.wrist_to_tcp()[:3, 3], [.16, 0, 0])
        np.testing.assert_allclose(self.robot.joint_limits, np.tile([-3, 3], (6, 1)))

    def test_arm_jacobian_known(self):
        J = arm_jacobian(self.robot, np.zeros(6))
        expected = np.zeros((6, 6))
        expected[1] = [.66, .56, .46, .36, .26, .16]
        expected[5] = 1
        np.testing.assert_allclose(J, expected, atol=1e-12)

    def test_body_frame_translation(self):
        J = whole_body_jacobian(self.robot, np.zeros(6), [2, 3, np.pi / 2], .1)
        np.testing.assert_allclose(J[:3, :2], [[0, -1], [1, 0], [0, 0]], atol=1e-12)
        np.testing.assert_allclose(J[:, 2], [-.76, 0, 0, 0, 0, 1], atol=1e-12)
        np.testing.assert_allclose(self.robot.forward(np.zeros(6), [2, 3, np.pi / 2], .1)[:3, 3], [2, 3.76, .3], atol=1e-12)

    def test_spatial_jacobian_random(self):
        self.path.write_text(fixture(spatial=True))
        robot = RobotKinematics(self.path)
        rng = np.random.default_rng(42)
        for _ in range(100):
            q = rng.uniform(-2.5, 2.5, 6)
            base = rng.uniform(-3, 3, 3)
            J = whole_body_jacobian(robot, q, base, .0259)
            np.testing.assert_allclose(J, finite_difference_jacobian(robot, q, base, .0259), atol=1e-8, rtol=0)

    def test_invalid(self):
        with self.assertRaises(ValueError):
            self.robot.forward([0] * 5)
        with self.assertRaises(ValueError):
            self.robot.forward([0] * 5 + [np.nan])
        with self.assertRaises(ValueError):
            RobotKinematics(self.path, tcp='missing')
        with self.assertRaises(ValueError):
            planar_transform([0, 0, 0], np.nan)


if __name__ == '__main__':
    unittest.main()
