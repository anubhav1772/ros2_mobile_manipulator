import importlib.util
import unittest
from types import SimpleNamespace
import numpy as np
from scripts.whole_body.dynamic_distance_jacobian import DynamicClearance,native_witness_gradient
from scripts.whole_body.dynamic_collision_constraints import RobustSettings,robust_rows,rate_constraints,stopping_distance
from scripts.whole_body.safety_supervisor import SafetySupervisor
from scripts.whole_body.validate_dynamic_collision import ClearanceAudit
from scripts.whole_body.qp_inverse_kinematics import solve_qp
from scripts.whole_body.motion_constraints import LinearConstraints


class TestDynamicCollision(unittest.TestCase):
    def setUp(self):
        self.cfg=RobustSettings(); self.B=np.vstack((np.eye(9),np.zeros((2,9))))
        self.v=np.zeros(11); self.g=np.zeros(11); self.g[0]=-1.; self.g[-1]=1.
    def row(self,gap=.03,gradient=True,capped=False):
        return DynamicClearance(('robot','world:planning_obstacle'),.02,.02+gap,capped,self.g.copy() if gradient else None)
    def test_robust_support(self):
        A,detail=robust_rows([self.row()],self.B,self.v,self.cfg)
        self.assertAlmostEqual(A.A[0,0],-1.)
        self.assertAlmostEqual(detail[0]['error_support_m_s'],.04)
        self.assertAlmostEqual(A.lower[0],-3*(.03-.03*.04)+.04)
    def test_adverse_residual_and_braking(self):
        self.v[0]=.1; self.v[-1]=-.01
        _,detail=robust_rows([self.row()],self.B,self.v,self.cfg)
        d=detail[0]; self.assertAlmostEqual(d['approach_m_s'],.11); self.assertAlmostEqual(d['adverse_residual_m_s'],.015)
        self.assertAlmostEqual(d['braking_m'],.11*.04+.11**2/.8)
    def test_capped_and_missing(self):
        self.assertEqual(robust_rows([self.row(.13,False,True)],self.B,self.v,self.cfg)[0].A.shape,(0,9))
        for r in [self.row(.01,False,True),self.row(.01,False),self.row(-.001),self.row(-.02)]:
            with self.assertRaises(ValueError): robust_rows([r],self.B,self.v,self.cfg)
    def test_zero_gradient_invariant(self):
        r=DynamicClearance(('a','b'),.01,.01004873,False,np.zeros(11))
        A,_=robust_rows([r],self.B,self.v,self.cfg)
        self.assertEqual(A.violation(np.zeros(9)),0.)
    def test_rate_limit(self):
        A=rate_constraints(np.zeros(9),.02,self.cfg)
        np.testing.assert_allclose(A.upper,np.asarray(self.cfg.command_acceleration)*.02)
        self.assertGreater(A.violation(np.ones(9)),0.)
    def test_braking_model(self):
        np.testing.assert_allclose(stopping_distance([-.1,0,.2],.04,.4),[0,0,.058])
    def test_native_witness_sign(self):
        class FakeMJ:
            @staticmethod
            def mj_jac(model,data,jp,jr,point,body): jp[0,0]=body
        g=native_witness_gradient(FakeMJ,SimpleNamespace(nv=11),None,1,2,([0,0,0],[1,0,0]))
        self.assertEqual(g[0],1.)
    def test_supervisor_latched_brake(self):
        sup=SafetySupervisor(); state=dict(q=np.zeros(7),dq=np.ones(7),base_twist=np.ones(3)); limits=np.tile([-1.,1.],(6,1))
        sup.brake(state,0.,'blocked',limits); sup.update(state,.02,.02,3.)
        self.assertEqual(sup.mode,'braking'); sup.brake(state,.1,'other',limits); self.assertEqual(sup.reason,'blocked')
        state['dq'][:]=0.; state['base_twist'][:]=0.
        for i in range(30): sup.update(state,.02,.04+i*.02,3.)
        self.assertEqual(sup.mode,'hold')
    def test_timeout(self):
        sup=SafetySupervisor(); state=dict(q=np.zeros(7),dq=np.ones(7),base_twist=np.ones(3))
        sup.brake(state,0.,'blocked',np.tile([-1.,1.],(6,1))); sup.update(state,.02,3.1,3.)
        self.assertEqual(sup.mode,'fault')
    def test_monitor_violation_and_braking(self):
        audit=ClearanceAudit(self.cfg)
        self.assertIsNone(audit.update([self.row(.01,False)],0.))
        self.assertTrue(audit.update([self.row(.005,False)],.01).startswith('braking_guard'))
        self.assertTrue(audit.update([self.row(-.001,False)],.02).startswith('measured_clearance_violation'))
        self.assertEqual(audit.report()['obstacle_violating_states'],1)
    def check_qp(self,backend):
        constraints,_=robust_rows([self.row(.015)],self.B,self.v,self.cfg)
        constraints=constraints.append(LinearConstraints(np.eye(9),np.full(9,-.2),np.full(9,.2)))
        J=np.eye(9); target=np.r_[.2,np.zeros(8)]
        step=solve_qp(J,target,constraints,.05,np.ones(9),backend,1e-7)
        self.assertIsNotNone(step.velocity); self.assertLessEqual(constraints.violation(step.velocity),1e-7)
        self.assertLess(step.velocity[0],.02)
    def test_reference_qp(self): self.check_qp('scipy')
    @unittest.skipUnless(importlib.util.find_spec('osqp'),'OSQP unavailable')
    def test_osqp(self): self.check_qp('osqp')

    @unittest.skipUnless(importlib.util.find_spec('mujoco'),'MuJoCo unavailable')
    def test_native_sphere_distance_fd(self):
        import mujoco
        model=mujoco.MjModel.from_xml_string('<mujoco><worldbody><geom name="wall" type="sphere" pos=".5 0 0" size=".1"/><body name="robot"><freejoint/><geom name="moving" type="sphere" size=".1" mass="1"/></body></worldbody></mujoco>')
        data=mujoco.MjData(model); mujoco.mj_forward(model,data)
        points=np.zeros(6); a=model.geom('moving').id; b=model.geom('wall').id
        d=mujoco.mj_geomDistance(model,data,a,b,1.,points)
        self.assertAlmostEqual(d,.3,places=6)
        g=native_witness_gradient(mujoco,model,data,model.body('robot').id,0,(points[:3],points[3:]))
        v=np.zeros(model.nv); v[0]=1.; values=[]
        for sign in (-1.,1.):
            probe=mujoco.MjData(model); probe.qpos[:]=data.qpos
            mujoco.mj_integratePos(model,probe.qpos,v,sign*1e-6); mujoco.mj_forward(model,probe)
            values.append(mujoco.mj_geomDistance(model,probe,a,b,1.,np.zeros(6)))
        self.assertAlmostEqual(g[0],-1.,places=5)
        self.assertAlmostEqual(g[0],(values[1]-values[0])/2e-6,places=5)


if __name__=='__main__': unittest.main()
