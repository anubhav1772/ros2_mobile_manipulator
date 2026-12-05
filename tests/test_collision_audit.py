import tempfile
import unittest
from pathlib import Path
from scripts.whole_body.collision_audit import audit, urdf_inventory

URDF = '''<robot name="test">
<link name="base_link"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
<link name="ur_arm_wrist_2_link"><collision><geometry><box size=".2 .2 .2"/></geometry></collision></link>
<link name="ur_arm_wrist_3_link"><collision><geometry><box size=".1 .1 .1"/></geometry></collision></link>
<link name="wrist_d435i_mount_link"/>
<link name="wrist_d435i_bottom_screw_frame"><collision><geometry><box size=".02505 .09 .025"/></geometry></collision></link>
<link name="front_lidar_link"><collision><geometry><cylinder radius=".0516" length=".0717"/></geometry></collision></link>
<joint name="a" type="revolute"><parent link="base_link"/><child link="ur_arm_wrist_2_link"/></joint>
<joint name="b" type="revolute"><parent link="ur_arm_wrist_2_link"/><child link="ur_arm_wrist_3_link"/></joint>
<joint name="c" type="fixed"><parent link="ur_arm_wrist_3_link"/><child link="wrist_d435i_mount_link"/></joint>
<joint name="d" type="fixed"><parent link="wrist_d435i_mount_link"/><child link="wrist_d435i_bottom_screw_frame"/></joint>
<joint name="e" type="fixed"><parent link="base_link"/><child link="front_lidar_link"/></joint>
</robot>'''
MJCF = '''<mujoco><worldbody><body name="base_link"><geom type="box" size=".5 .5 .5"/>
<frame><geom type="cylinder" size=".0516 .03585"/></frame>
<body name="ur_arm_wrist_2_link"><geom type="box" size=".1 .1 .1"/>
<body name="ur_arm_wrist_3_link"><geom type="box" size=".05 .05 .05"/>
<frame><geom type="box" size=".012525 .045 .0125"/>VISUAL</frame>
</body></body></body><geom name="floor" type="plane" size="5 5 .1"/></worldbody>CONTACT</mujoco>'''


class TestCollisionAudit(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        root = Path(self.tmp.name)
        self.u, self.p, self.v = (root / name for name in ('r.urdf', 'p.xml', 'v.xml'))
        self.u.write_text(URDF)
        self.p.write_text(MJCF.replace('VISUAL', '').replace('CONTACT', ''))
        self.v.write_text(MJCF.replace('VISUAL', '<geom type="box" size=".012525 .045 .0125" group="1" contype="0" conaffinity="0"/>').replace('CONTACT', ''))

    def tearDown(self):
        self.tmp.cleanup()

    def report(self):
        return audit(self.u, self.p, self.v)

    def test_fixed_fusion(self):
        camera = next(g for g in urdf_inventory(self.u) if g['category'] == 'wrist_camera')
        self.assertEqual(camera['body'], 'ur_arm_wrist_3_link')

    def test_inventory_and_visual_filter(self):
        r = self.report()
        self.assertTrue(r['inventory_passed'])
        self.assertFalse(r['planning_safety_validated'])
        self.assertEqual(r['visual']['visual_only_count'], 1)

    def test_parent_filtered_sensor_pair(self):
        gaps = self.report()['physics']['sensor_filter_gaps']
        self.assertTrue(any('wrist_camera' in p['categories'] and 'parent_child_filter' in p['native_filter_reasons'] for p in gaps))

    def test_explicit_exclusion_not_allowed_policy(self):
        for path in (self.p, self.v):
            path.write_text(path.read_text().replace('</mujoco>', '<contact><exclude body1="base_link" body2="ur_arm_wrist_3_link"/></contact></mujoco>'))
        gaps = self.report()['physics']['sensor_filter_gaps']
        self.assertTrue(any('explicit_body_exclude' in p['native_filter_reasons'] and 'wrist_camera' in p['categories'] for p in gaps))

    def test_missing_camera(self):
        self.p.write_text(self.p.read_text().replace('<geom type="box" size=".012525 .045 .0125"/>', ''))
        self.assertFalse(self.report()['inventory_passed'])

    def test_pose_difference(self):
        self.v.write_text(self.v.read_text().replace('<frame><geom type="box" size=".012525', '<frame pos=".01 0 0"><geom type="box" size=".012525'))
        self.assertFalse(self.report()['inventory_passed'])


if __name__ == '__main__':
    unittest.main()
