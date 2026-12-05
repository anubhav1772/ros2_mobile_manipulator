import unittest
from copy import deepcopy
from scripts.whole_body.collision_policy import CollisionPolicy, assess_distance, pair_key
from scripts.whole_body.validate_collision_policy import characterize, summarize, validate_report


def p(a,b,source,cats,eligible=True):
    return dict(geom_a=a,geom_b=b,policy=source,categories=cats,native_filter_eligible=eligible,native_filter_reasons=[] if eligible else ['parent_child_filter'])


class TestPolicy(unittest.TestCase):
    def setUp(self):
        self.pairs = [p('arm:0','cam:0','check_sensor_clearance',['arm','wrist_camera'],False), p('wheel:0','world:floor','allow_wheel_floor',['wheel','environment']), p('body:0','cam:0','review_fixed_clearance',['arm','wrist_camera'],False), p('joint:0','arm:0','review_mechanical_pair',['arm'],False), p('body:0','world:floor','check_clearance',['chassis','environment']), p('cam:0','world:floor','check_sensor_clearance',['wrist_camera','environment'])]
        self.cfg = dict(schema_version=1,margins_m=dict(self_collision=.01,sensor=.02,environment=.03,fixed_camera=.005),clearance_overrides=[dict(pair=['cam:0','arm:0'],margin_m=.005,reason='test'),dict(pair=['body:0','world:floor'],margin_m=.02,reason='test')],review_decisions=[dict(pair=['arm:0','joint:0'],decision='mechanical_overlap',status='proposed',reason='test')])
    def policy(self): return CollisionPolicy(self.cfg,self.pairs)
    def test_defaults_overrides_and_symmetry(self):
        pol=self.policy()
        self.assertEqual(pol.decision('arm:0','cam:0').margin_m,.005)
        self.assertEqual(pol.decision('cam:0','arm:0'),pol.decision('arm:0','cam:0'))
        self.assertEqual(pol.decision('body:0','world:floor').margin_m,.02)
        self.assertEqual(pol.decision('cam:0','world:floor').margin_m,.03)
        self.assertFalse(pol.decision('arm:0','cam:0').native_filter_eligible)
    def test_functional_and_fixed(self):
        pol=self.policy()
        self.assertEqual(pol.decision('wheel:0','world:floor').category,'functional_contact')
        self.assertEqual(pol.decision('body:0','cam:0').margin_m,.005)
    def test_pending_fails_closed(self):
        pol=self.policy()
        self.assertEqual(pol.decision('arm:0','joint:0').category,'unresolved')
        with self.assertRaises(ValueError): pol.clearance_pairs()
    def test_approval_requires_identity(self):
        self.cfg['review_decisions'][0]['status']='approved'
        with self.assertRaises(ValueError): self.policy()
        self.cfg['review_decisions'][0]['reviewed_by']='local reviewer'
        pol=self.policy()
        self.assertEqual(pol.decision('arm:0','joint:0').category,'mechanical_overlap')
        self.assertEqual(len(pol.clearance_pairs()),4)
    def test_review_as_clearance(self):
        self.cfg['review_decisions'][0].update(status='approved',reviewed_by='local reviewer',decision='clearance',margin_m=.002)
        self.assertEqual(self.policy().decision('arm:0','joint:0').margin_m,.002)
    def test_invalid_rules(self):
        for mode in ('duplicate','unknown','negative','nan','protected'):
            cfg=deepcopy(self.cfg)
            if mode=='duplicate': cfg['clearance_overrides'].append(cfg['clearance_overrides'][0])
            elif mode=='unknown': cfg['clearance_overrides'][0]['pair']=['missing','arm:0']
            elif mode=='negative': cfg['clearance_overrides'][0]['margin_m']=-1
            elif mode=='nan': cfg['clearance_overrides'][0]['margin_m']=float('nan')
            else: cfg['review_decisions'][0]['pair']=['cam:0','world:floor']
            with self.subTest(mode=mode), self.assertRaises(ValueError): CollisionPolicy(cfg,self.pairs)
    def test_capped_distance(self):
        d=self.policy().decision('arm:0','cam:0')
        self.assertEqual(assess_distance(d,.006,True),'satisfied')
        self.assertEqual(assess_distance(d,.004,True),'unknown')
        self.assertEqual(assess_distance(d,.004,False),'violated')
        self.assertEqual(assess_distance(d,-.001,False),'violated')
    def test_offline_report_and_random_not_gate(self):
        pairs=[]
        for r in self.pairs:
            row=deepcopy(r)
            for g in ('home','gripper','random'):
                row[g]=dict(minimum_or_lower_bound_m=.05 if g!='random' else -.001,minimum_capped=False,penetration_poses=int(g=='random'))
            pairs.append(row)
        inv=dict(inventory_passed=True,physics={'pairs':self.pairs},visual={'pairs':self.pairs})
        report=dict(query_validation_passed=True,comparison={'consistent':True},comparison_tolerance_m=1e-5,cutoff_m=.1,urdf='robot.urdf',physics=dict(model='p.xml',pairs=pairs),visual=dict(model='v.xml',pairs=deepcopy(pairs)))
        paths=dict(urdf='robot.urdf',physics='p.xml',visual='v.xml')
        rec=validate_report(inv,report,paths)
        self.cfg['review_decisions'][0].update(status='approved',reviewed_by='reviewer')
        summary=summarize(characterize(self.policy(),rec))
        self.assertTrue(summary['policy_ready_for_sampled_home_and_gripper'])
        self.assertEqual(summary['pair_status_counts']['random']['violated'],4)
        report['visual']['pairs'].pop()
        with self.assertRaises(ValueError): validate_report(inv,report,paths)

if __name__=='__main__': unittest.main()
