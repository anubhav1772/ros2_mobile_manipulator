import unittest
import numpy as np
from scripts.whole_body.optimize_camera_mount import (candidate_offsets, candidate_config, attachment_ok, grid_angles, summarize_comparison)


class TestCameraMountOptimization(unittest.TestCase):
    def test_offsets(self):
        x = np.array(candidate_offsets(10,30))
        np.testing.assert_array_equal(x[0],np.zeros(3))
        self.assertTrue((np.linalg.norm(x,axis=1)<=.03000001).all())
        self.assertEqual(len(x),len(set(map(tuple,x))))
        self.assertTrue(any(np.allclose(v,[0,0,.03]) for v in x))

    def test_configuration_copy(self):
        cfg = {'mounts':{'wrist_d435i':{'xyz':[0,-.07425,-.0181],'rpy':[0,-1.13,1.57],'bracket_length_m':.04},'base_d435i':{'xyz':[.5,0,.2]}}}
        new = candidate_config(cfg,[.01,0,.02])
        np.testing.assert_allclose(new['mounts']['wrist_d435i']['xyz'],[.01,-.07425,.0019])
        self.assertEqual(cfg['mounts']['wrist_d435i']['xyz'],[0,-.07425,-.0181])
        self.assertEqual(new['mounts']['wrist_d435i']['rpy'],cfg['mounts']['wrist_d435i']['rpy'])
        self.assertEqual(new['mounts']['base_d435i'],cfg['mounts']['base_d435i'])

    def test_attachment(self):
        self.assertTrue(attachment_ok(-.009))
        for d in (0,.003,-.0001,-.02): self.assertFalse(attachment_ok(d))

    def test_grid(self):
        angles=grid_angles(np.full(6,-2*np.pi),np.full(6,2*np.pi),np.zeros(7),31)
        self.assertEqual(angles.shape,(961,2))
        np.testing.assert_allclose(angles.min(axis=0),[-np.pi,-np.pi])
        np.testing.assert_allclose(angles.max(axis=0),[np.pi,np.pi])

    def test_no_cancellation(self):
        result=summarize_comparison([[.03,-.001],[.02,.015]],[[0,.03],[.02,.03]],[.02,.02],1e-5)
        self.assertEqual(result['new_penetration_events'],1)
        self.assertEqual(result['new_margin_violation_events'],2)
        self.assertEqual(result['margin_clear_poses'],0)

    def test_invalid(self):
        with self.assertRaises(ValueError): candidate_offsets(0,30)
        with self.assertRaises(ValueError): grid_angles(np.zeros(6),np.ones(6),np.zeros(7),4)
        with self.assertRaises(ValueError): summarize_comparison([[np.nan]],[[0]],[.02],1e-5)


class TestNativeMountTranslation(unittest.TestCase):
    def test_explicit_distance_after_translation(self):
        try:
            import mujoco
        except ImportError:
            self.skipTest('MuJoCo unavailable')
        model=mujoco.MjModel.from_xml_string('<mujoco><worldbody><body><geom name="a" type="box" size=".01 .01 .01" contype="0" conaffinity="0"/><geom name="b" type="box" pos=".05 0 0" size=".01 .01 .01"/></body></worldbody></mujoco>')
        data=mujoco.MjData(model)
        a,b=model.geom('a').id,model.geom('b').id
        witness=np.zeros(6)
        mujoco.mj_forward(model,data)
        self.assertAlmostEqual(mujoco.mj_geomDistance(model,data,a,b,.1,witness),.03,places=6)
        model.geom_pos[b,0]+=.01
        mujoco.mj_forward(model,data)
        self.assertAlmostEqual(mujoco.mj_geomDistance(model,data,a,b,.1,witness),.04,places=6)


if __name__=='__main__': unittest.main()
