import unittest
import numpy as np
from scripts.whole_body.dynamic_actuator_tracking import CASES, ARM_DELTA, BASE_COMMAND, quintic, reference


class TrackingReferenceTests(unittest.TestCase):
    home = np.array([-np.pi/2, -1.57, 0., -1.57, 0., 0., .7929])

    def test_quintic_endpoints(self):
        self.assertEqual(quintic(0., 2.), (0., 0.))
        self.assertEqual(quintic(2., 2.), (1., 0.))
        self.assertEqual(quintic(3., 2.), (1., 0.))

    def test_endpoints(self):
        for case in CASES:
            for t in (0., 6.):
                u,q,dq = reference(t,self.home,case)
                np.testing.assert_allclose(u,0.)
                np.testing.assert_allclose(q,self.home)
                np.testing.assert_allclose(dq,0.)

    def test_isolated_and_combined(self):
        for case in CASES:
            u,q,dq = reference(2.5,self.home,case)
            np.testing.assert_allclose(u, BASE_COMMAND if case in ('base-only','combined') else 0.)
            np.testing.assert_allclose(q,self.home+np.r_[ARM_DELTA,0.] if case in ('arm-only','combined') else self.home)
            np.testing.assert_allclose(dq,0.)

    def test_derivative_and_limits(self):
        M=np.array([[1,-1,-.5945],[1,1,.5945],[1,1,-.5945],[1,-1,.5945]])/.0759
        for t in np.linspace(0.,6.,121):
            u,q,dq=reference(t,self.home,'combined')
            fd=(reference(t+1e-5,self.home,'combined')[1]-reference(t-1e-5,self.home,'combined')[1])/2e-5
            np.testing.assert_allclose(fd,dq,atol=1e-8)
            self.assertLessEqual(np.max(np.abs(M@u)),12.)
            self.assertLessEqual(np.max(np.abs(dq)),1.)
            self.assertEqual(q[-1],self.home[-1])

    def test_bad_input(self):
        with self.assertRaises(ValueError): reference(0.,self.home,'invalid')
        with self.assertRaises(ValueError): quintic(0.,0.)


if __name__ == '__main__': unittest.main()
