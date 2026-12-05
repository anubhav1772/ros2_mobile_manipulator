import copy
import unittest
import importlib.util
import tempfile
from pathlib import Path
import numpy as np
from scripts.whole_body.optimize_bracket_geometry import design_config, pose_matrix, rotation_from_z, matrix_to_rpy, directions, compare_workspace, geometry_variant, pair_margins, fixed_thresholds, blockers, CHASSIS_FLOOR

CONFIG = {'mounts': {'base_d435i': {'untouched': True}, 'wrist_d435i': {'xyz': [0., -.07425, -.0181], 'rpy': [0., -1.1344640138, 1.5707963268], 'bracket_length_m': .04, 'bracket_width_m': .025, 'bracket_mass_kg': .0175}}}

class TestBracketGeometry(unittest.TestCase):
    def test_endpoints_and_extrinsics(self):
        for axis in directions():
            anchor = np.array([.01,-.04,-.025]); length=.06
            cfg, center, R = design_config(CONFIG,anchor,axis,length,.02)
            m=cfg['mounts']['wrist_d435i']
            cam=pose_matrix(m['xyz'],m['rpy'])
            B=cam @ pose_matrix(m['bracket_xyz'],m['bracket_rpy'])
            np.testing.assert_allclose(B[:3,3],center,atol=1e-12)
            np.testing.assert_allclose(B[:3,:3],R,atol=1e-12)
            np.testing.assert_allclose(center-length/2*R[:,2],anchor,atol=1e-12)
            np.testing.assert_allclose(center+length/2*R[:,2],cam[:3,3],atol=1e-12)
            self.assertEqual(m['rpy'],CONFIG['mounts']['wrist_d435i']['rpy'])
    def test_config_unchanged_and_density(self):
        old=copy.deepcopy(CONFIG)
        cfg,_,_=design_config(CONFIG,[0,0,0],[0,0,1],.08,.025)
        self.assertEqual(CONFIG,old)
        self.assertEqual(cfg['mounts']['base_d435i'],old['mounts']['base_d435i'])
        self.assertAlmostEqual(cfg['mounts']['wrist_d435i']['bracket_mass_kg'],.035)
    def test_rotation(self):
        for axis in ([0,0,1],[0,1,0],[1,0,0],[-1,2,3]):
            R=rotation_from_z(axis)
            np.testing.assert_allclose(R.T@R,np.eye(3),atol=1e-12)
            self.assertAlmostEqual(np.linalg.det(R),1.)
            np.testing.assert_allclose(R[:,2],np.array(axis)/np.linalg.norm(axis),atol=1e-12)
    def test_rpy_gimbal(self):
        for pitch in (-np.pi/2,np.pi/2):
            R=pose_matrix([0,0,0],[.3,pitch,.7])[:3,:3]
            np.testing.assert_allclose(pose_matrix([0,0,0],matrix_to_rpy(R))[:3,:3],R,atol=1e-12)
    def test_invalid(self):
        for axis in ([0,0,0],[0,1,float('nan')],[1,2]):
            with self.assertRaises(ValueError): rotation_from_z(axis)
        with self.assertRaises(ValueError): design_config(CONFIG,[0,0,0],[0,0,1],-.01,.02)
    def test_pair_specific_margin(self):
        other = frozenset(('wrist', 'world:floor'))
        old = {CHASSIS_FLOOR: {'margin_m': .03}, other: {'margin_m': .03}}
        np.testing.assert_allclose(pair_margins([CHASSIS_FLOOR, other], old, .02), [.02, .03])
        self.assertEqual(old[CHASSIS_FLOOR]['margin_m'], .03)
        with self.assertRaises(ValueError): pair_margins([CHASSIS_FLOOR], old, 0.)
    def test_fixed_thresholds_and_blockers(self):
        base = np.array([.015, .027, .017])
        np.testing.assert_allclose(fixed_thresholds(base, .02), [.015, .02, .017])
        limits = fixed_thresholds(base, .02, .005)
        np.testing.assert_allclose(limits, [.005]*3)
        pairs = [frozenset(('camera', str(i))) for i in range(3)]
        bad = blockers(pairs, [.006, -.001, .004], limits)
        self.assertEqual(len(bad), 2)
        self.assertEqual(bad[0]['distance_m'], -.001)
        self.assertEqual(bad[1]['required_m'], .005)
    def test_workspace(self):
        old=np.array([[.03,.03],[.03,.03],[-.01,.03],[.03,.03]])
        new=np.array([[-.01,.03],[.01,.03],[.03,.03],[-.01,.03]])
        out=compare_workspace(new,old,np.array([.02,.02]),np.array([1,1,1,0]),1e-5)
        self.assertEqual(out['intrinsic_clear_poses'],3)
        self.assertEqual(out['new_penetration_events'],1)
        self.assertEqual(out['new_margin_events'],2)
        self.assertEqual(out['margin_clear_poses'],1)
        self.assertEqual(out['lost_margin_clear_poses'],2)

@unittest.skipUnless(importlib.util.find_spec('mujoco'), 'MuJoCo unavailable')
class TestNativeBracketGeometry(unittest.TestCase):
    def test_compiled_size_and_pose(self):
        import mujoco
        xml = '<mujoco><worldbody><body name="ur_arm_wrist_3_link"><geom type="box" size=".0125 .0125 .02"/><geom name="probe" type="box" size=".01 .01 .01" pos=".1 0 0"/></body></worldbody></mujoco>'
        inventory = {'geometries':[{'id':'wrist_d435i_mount_link:0','group':0,'shape':[.0125,.0125,.02],'name':None}]}
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'fixture.xml'; path.write_text(xml)
            model, inv=geometry_variant(path,inventory,.02,.06)
            b=model.geom('candidate_wrist_bracket').id; h=model.geom('probe').id
            data=mujoco.MjData(model)
            np.testing.assert_allclose(model.geom_size[b],[.01,.01,.03])
            model.geom_sameframe[b] = mujoco.mjtSameFrame.mjSAMEFRAME_NONE
            model.geom_pos[b]=[.02,0,0]
            mujoco.mj_kinematics(model,data)
            np.testing.assert_allclose(data.geom_xpos[b], [.02,0,0], atol=1e-9)
            d=mujoco.mj_geomDistance(model,data,b,h,.2,np.zeros(6))
            self.assertAlmostEqual(d,.06,places=6)
            R=rotation_from_z([1,0,0]); mujoco.mju_mat2Quat(model.geom_quat[b],np.ascontiguousarray(R).ravel())
            mujoco.mj_kinematics(model,data)
            d=mujoco.mj_geomDistance(model,data,b,h,.2,np.zeros(6))
            self.assertAlmostEqual(d,.04,places=6)
            self.assertEqual(path.read_text(),xml)
            self.assertEqual(inv['geometries'][0]['name'],'candidate_wrist_bracket')

if __name__=='__main__': unittest.main()
