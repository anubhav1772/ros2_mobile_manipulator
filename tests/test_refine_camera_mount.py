import unittest
import numpy as np
from scripts.whole_body.refine_camera_mount import candidate, events
from scripts.whole_body.optimize_bracket_geometry import pose_matrix

CONFIG={'mounts':{'wrist_d435i':{'xyz':[0,-.07425,-.01810],'rpy':[0,-1.1344640138,1.5707963268],'bracket_length_m':.04,'bracket_width_m':.025,'bracket_mass_kg':.0175}}}

class TestRefinement(unittest.TestCase):
    def test_zero_adjustment(self):
        cfg,center,R=candidate(CONFIG,0,0,0)
        m=cfg['mounts']['wrist_d435i']; old=CONFIG['mounts']['wrist_d435i']
        T=pose_matrix(old['xyz'],old['rpy'])
        np.testing.assert_allclose(center,T[:3,3]-.02*T[:3,2])
        np.testing.assert_allclose(R,T[:3,:3])
        self.assertAlmostEqual(m['bracket_mass_kg'],.0063)
        self.assertEqual(old['bracket_width_m'],.025)
    def test_tip_and_orientation(self):
        cfg,c,R=candidate(CONFIG,-5,2.5,10)
        m=cfg['mounts']['wrist_d435i']; T=pose_matrix(m['xyz'],m['rpy'])
        np.testing.assert_allclose(c+.02*R[:,2],T[:3,3],atol=1e-12)
        np.testing.assert_allclose((T@pose_matrix(m['bracket_xyz'],m['bracket_rpy']))[:3,:3],R,atol=1e-10)
        self.assertEqual(m['rpy'],CONFIG['mounts']['wrist_d435i']['rpy'])
    def test_events(self):
        b=np.array([[.02,.03],[.02,.03]])
        v=np.array([[-.001,.025],[-.002,-.003]])
        s=events(v,b,np.array([.005,.02]),1e-5,np.array([True,False]))
        self.assertEqual(s['new_penetrations'],1)
        self.assertEqual(s['new_margin_violations'],1)
        self.assertEqual(s['evaluated_poses'],1)
