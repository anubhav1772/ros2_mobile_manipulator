"""Synthetic policy/constraint tests plus optional native MuJoCo witness regression."""
import importlib.util
import tempfile
import unittest
from pathlib import Path
import numpy as np
from scripts.whole_body.collision_constraints import Clearance, CollisionSettings, CollisionBlocked, collision_constraints
from scripts.whole_body.collision_aware_ik import CollisionAwareIK, check_sample
from scripts.whole_body.qp_inverse_kinematics import QPIK, solve_qp
from scripts.whole_body.validate_collision_aware_ik import audit_clearances
from scripts.whole_body.validate_qp_ik import audit_history
from scripts.whole_body.forward_kinematics import planar_transform
from scripts.whole_body.motion_constraints import LinearConstraints


def row(d=.04, margin=.02, gradient=None, capped=False, pair=('a','b')):
    return Clearance(pair,margin,d,capped,gradient)


class RigidTCP:
    """Synthetic planar TCP at base origin; arm has no influence in this fixture."""
    joint_limits = np.tile([-2.,2.],(6,1))

    def forward(self,q,base_pose=None,base_z=0.):
        return np.eye(4) if base_pose is None else planar_transform(base_pose,base_z)

    def evaluate(self,q):
        return np.eye(4),np.zeros((6,3)),np.zeros((6,3))


class Wall:
    """Analytic positive separation to planes x=.10 and optionally y=.10."""
    def __init__(self, second=False, capped=True, missing=False):
        self.second,self.capped,self.missing = second,capped,missing

    def sample(self,q,base,z,gradients=False):
        R = planar_transform(base)[:2,:2]
        rows = []
        for i in range(2 if self.second else 1):
            d = .1-base[i]
            cap = self.capped and d >= .1
            g = np.r_[-R[i],np.zeros(7)] if gradients and not self.missing else None
            rows.append(row(min(d,.1) if cap else d,gradient=None if cap else g,capped=cap,pair=('robot',f'world:wall{i}')))
        return rows


class TestConstraintConstruction(unittest.TestCase):
    def test_activation_and_sign(self):
        cfg=CollisionSettings(); g=np.arange(9,dtype=float)
        rows=[row(.08,gradient=g),row(.1,capped=True),row(.03,gradient=g,pair=('c','d')),row(.015,gradient=g,pair=('e','f'))]
        c,active=collision_constraints(rows,cfg)
        self.assertEqual(active,[('c','d'),('e','f')]); np.testing.assert_allclose(c.A,[g,g]); np.testing.assert_allclose(c.lower,[-.05,.025]); self.assertTrue(np.isposinf(c.upper).all())
        c,_=collision_constraints(rows,cfg,False); np.testing.assert_array_equal(c.A,[g[3:],g[3:]])

    def test_unavailable_and_short_cutoff(self):
        for r in (row(.03),row(-.01,gradient=np.zeros(9)),row(.04,capped=True),row(.03,gradient=np.full(9,np.nan))):
            with self.subTest(r=r),self.assertRaises(CollisionBlocked): collision_constraints([r],CollisionSettings())

    def test_zero_gradient_is_not_missing(self):
        c,_=collision_constraints([row(.03,gradient=np.zeros(9))],CollisionSettings()); self.assertEqual(c.violation(np.zeros(9)),0.)
        c,_=collision_constraints([row(.015,gradient=np.zeros(9))],CollisionSettings()); self.assertGreater(c.violation(np.zeros(9)),0.)

    def test_sample_guard(self):
        prev={('a','b'):.01}
        self.assertFalse(check_sample([row(.019)],prev,1e-6)); self.assertTrue(check_sample([row(.02)],prev,1e-6))
        self.assertFalse(check_sample([row(.014)],{('a','b'):-.005},1e-6))
        self.assertTrue(check_sample([row(.016)],{('a','b'):-.005},1e-6))

    def test_config_validation(self):
        for kwargs in ({'alpha':0},{'integration_samples':0},{'allow_recovery':1}):
            with self.assertRaises(ValueError): CollisionSettings(**kwargs)


class TestReferenceController(unittest.TestCase):
    backend='scipy'

    def setUp(self):
        self.s=QPIK(RigidTCP(),backend=self.backend,max_iterations=180)
        self.cfg=CollisionSettings(); self.q=np.zeros(6)

    def run_case(self,target,base=(0.,0.,0.),oracle=None,cfg=None):
        o=Wall() if oracle is None else oracle; cfg=self.cfg if cfg is None else cfg
        r=CollisionAwareIK(self.s,o,cfg).solve(self.q,target,base,True)
        return r,audit_clearances(o,r,0.,True,cfg)

    def test_inactive_equivalence(self):
        t=[-.02,0.,0.]; r,a=self.run_case(t); ref=self.s.solve(self.q,t,whole_body=True)
        self.assertTrue(r.converged and a['passed']); np.testing.assert_allclose(r.base_history,ref.base_history,atol=1e-8)
        self.assertEqual(np.max(r.active_count_history),0)

    def test_blocked_wall(self):
        r,a=self.run_case([.2,0.,0.]); self.assertFalse(r.converged); self.assertTrue(a['passed']); self.assertGreater(np.max(r.active_count_history),0)
        self.assertGreater(r.base_pose[0],.07); self.assertLessEqual(r.base_pose[0],.080001); self.assertTrue(audit_history(self.s,r)['passed'])
        ordinary=self.s.solve(self.q,[.2,0.,0.],whole_body=True); self.assertFalse(audit_clearances(Wall(),ordinary,0.,True,self.cfg)['passed'])

    def test_two_active_planes(self):
        r,a=self.run_case([.2,.2,0.],oracle=Wall(second=True)); self.assertFalse(r.converged); self.assertTrue(a['passed']); self.assertEqual(np.max(r.active_count_history),2)
        np.testing.assert_allclose(r.base_pose[:2],[.08,.08],atol=1e-4)

    def test_safe_goal_near_wall(self):
        r,a=self.run_case([.06,0.,0.]); self.assertTrue(r.converged and a['passed']); self.assertGreater(np.max(r.active_count_history),0)

    def test_initial_violation_and_penetration(self):
        r,a=self.run_case([.09,0.,0.],base=(.09,0.,0.)); self.assertEqual(r.status,'initial_clearance_violation'); self.assertEqual(r.iterations,0)
        r,a=self.run_case([.11,0.,0.],base=(.11,0.,0.)); self.assertEqual(r.status,'invalid_clearance'); self.assertEqual(r.iterations,0)
        r,a=self.run_case([.06,0.,0.],base=(.06,0.,0.),oracle=Wall(missing=True)); self.assertEqual(r.status,'invalid_gradient'); self.assertFalse(r.converged)

    def test_recovery(self):
        cfg=CollisionSettings(allow_recovery=True); r,a=self.run_case([.03,0.,0.],base=(.085,0.,0.),cfg=cfg)
        self.assertTrue(r.converged); self.assertTrue(a['recovery_passed']); self.assertFalse(a['passed']); self.assertEqual(a['penetrating_pair_samples'],0)

    def test_intermediate_clearance_guard(self):
        class NarrowObstacle:
            def sample(self,q,base,z,gradients=False):
                x=base[0]; d=.06-.05*np.exp(-((x-.0125)/.003)**2)
                dd=.1*(x-.0125)/.003**2*np.exp(-((x-.0125)/.003)**2)
                g=np.r_[dd*planar_transform(base)[0,:2],np.zeros(7)] if gradients else None
                return [row(d,gradient=g)]
        r,a=self.run_case([.2,0.,0.],oracle=NarrowObstacle())
        self.assertGreater(r.rejected_steps,0)
        self.assertTrue(a['passed']); self.assertFalse(r.converged)

    def test_recovery_infeasible_fixed_base(self):
        cfg=CollisionSettings(allow_recovery=True); r=CollisionAwareIK(self.s,Wall(),cfg).solve(self.q,[.03,0.,0.],(.085,0.,0.),False)
        self.assertFalse(r.converged); self.assertEqual(r.iterations,0); self.assertEqual(r.status,'primal_infeasible')


@unittest.skipUnless(importlib.util.find_spec('osqp'),'OSQP unavailable')
class TestOSQPController(TestReferenceController):
    backend='osqp'


@unittest.skipUnless(importlib.util.find_spec('mujoco'),'MuJoCo unavailable')
class TestNativeOracle(unittest.TestCase):
    def test_static_obstacle_witness(self):
        import mujoco
        from scripts.whole_body.forward_kinematics import ARM_JOINTS
        from scripts.whole_body.collision_distance import CollisionDistance
        from scripts.whole_body.distance_jacobian import DistanceJacobian
        from scripts.whole_body.collision_policy import CollisionPolicy
        from scripts.whole_body.collision_constraints import MujocoClearanceOracle
        arms=''.join(f'<body name="arm{i}" pos="0 0 0.1"><joint name="{n}" type="hinge"/><inertial pos="0 0 0" mass="1" diaginertia=".01 .01 .01"/></body>' for i,n in enumerate(ARM_JOINTS))
        xml=f'<mujoco><worldbody><geom name="wall" type="sphere" pos=".13 0 0" size=".05"/><body name="base"><freejoint name="root_joint"/><geom name="robot" type="sphere" size=".05"/>{arms}</body></worldbody></mujoco>'
        with tempfile.TemporaryDirectory() as tmp:
            path=Path(tmp)/'fixture.xml'; path.write_text(xml)
            m=mujoco.MjModel.from_xml_path(str(path)); d=mujoco.MjData(m); mujoco.mj_forward(m,d)
            geoms=[dict(id=n,name=n,body=b,type='sphere',shape=(.05,),group=0,contype=1,conaffinity=1) for n,b in [('robot','base'),('wall','world')]]
            pair=dict(geom_a='robot',geom_b='wall',categories=['arm','environment'],policy='check_clearance',native_filter_eligible=True)
            inv=dict(geometries=geoms,pairs=[pair]); backend=CollisionDistance(m,path,inv,.1)
            cfg=dict(schema_version=1,margins_m=dict(self_collision=.01,sensor=.02,environment=.02,fixed_camera=.005))
            policy=CollisionPolicy(cfg,[pair]); settings=CollisionSettings(); oracle=MujocoClearanceOracle(DistanceJacobian(backend),policy,d,settings)
            r=oracle.sample(np.zeros(6),np.zeros(3),0.,True)[0]; self.assertAlmostEqual(r.distance,.03,places=6); np.testing.assert_allclose(r.gradient,[-1,0,0,0,0,0,0,0,0],atol=1e-6)
            c,_=collision_constraints([r],settings); self.assertAlmostEqual(c.lower[0],-.05,places=6)
            unresolved=CollisionPolicy(cfg,[dict(pair,policy='review_mechanical_pair')])
            with self.assertRaises(ValueError): MujocoClearanceOracle(DistanceJacobian(backend),unresolved,d,settings)
