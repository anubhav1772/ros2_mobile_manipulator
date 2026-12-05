import unittest
import numpy as np
from scripts.whole_body.validate_wrist_clearance import sweep_axes, sampled_intervals, summarize, review_rows


class TestWristClearance(unittest.TestCase):
    def test_axes(self):
        a = sweep_axes(np.zeros(7), np.full(6, -2*np.pi), np.full(6, 2*np.pi), 361, 721, 91)
        self.assertEqual(a['grid'].shape, (8281, 2))
        self.assertEqual(a['q6'].shape, (721, 2))
        np.testing.assert_array_equal(a['q6'][:, 0], 0)
        np.testing.assert_allclose(a['grid'].min(axis=0), [-np.pi, -np.pi])
        np.testing.assert_allclose(a['grid'].max(axis=0), [np.pi, np.pi])

    def test_invalid_axes(self):
        with self.assertRaises(ValueError):
            sweep_axes(np.zeros(7), -np.ones(6), np.ones(6), 4, 5, 5)

    def test_intervals(self):
        self.assertEqual(sampled_intervals(np.arange(6), [True, True, False, True, False, True]), [[0., 1.], [3., 3.], [5., 5.]])
        self.assertEqual(sampled_intervals(np.arange(2), [False, False]), [])

    def test_summary(self):
        s = summarize(np.array([[0,0],[0,1],[0,2]]), np.array([.1,-.01,.015]), np.array([True,False,False]), .02, 1e-5)
        self.assertEqual(s['penetration_samples'], 1)
        self.assertEqual(s['below_margin_samples'], 2)
        self.assertEqual(s['minimum_q5_q6_rad'], [0,1])
        self.assertTrue(s['maximum_capped'])

    def test_review_never_auto_allows(self):
        d = dict(minimum_or_lower_bound_m=-.01, minimum_capped=False, penetration_poses=1, q_rad=[0]*7)
        p = dict(geom_a='a',geom_b='b',body_a='A',body_b='B',policy='review_mechanical_pair',native_filter_eligible=False,categories=['arm'],native_filter_reasons=['parent_child_filter'],home=d,gripper=d,random=d)
        r = review_rows({'physics':{'pairs':[p]}})
        self.assertEqual(r[0]['decision'], 'UNRESOLVED')
        self.assertEqual(r[0]['home_min_mm'], -10)


if __name__ == '__main__':
    unittest.main()
