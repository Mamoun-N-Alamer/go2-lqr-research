import unittest
import numpy as np
from controllers.wrench_lqr import allocate_wrench, discrete_lqr, grasp_matrix


class TestWrenchLQR(unittest.TestCase):
    def setUp(self):
        self.feet = np.array([[.2,-.14,-.27],[.2,.14,-.27],
                              [-.2,-.14,-.27],[-.2,.14,-.27]])
        self.w = np.array([0.,0.,150.,0.,0.,0.])
        self.ref = np.linalg.pinv(grasp_matrix(self.feet)) @ self.w
        self.J = .1*np.eye(12)
        self.bias = np.zeros(12)
        self.lower = np.full(12, -20.)
        self.upper = np.full(12, 20.)

    def allocate(self, wrench):
        return allocate_wrench(wrench, self.feet, self.J, self.bias,
                               self.lower, self.upper, .4, self.ref)

    def test_static_allocation(self):
        r = self.allocate(self.w)
        np.testing.assert_allclose(r.achieved_wrench, self.w, atol=1e-9)
        np.testing.assert_allclose(r.forces.reshape(4,3)[:,2], 37.5)
        np.testing.assert_allclose(r.torques, -self.J.T@r.forces)

    def test_constrained_allocation(self):
        self.lower[:] = -4
        self.upper[:] = 4
        r = self.allocate([150, 30, 150, 0, 0, 0])
        f = r.forces.reshape(4,3)
        self.assertTrue(r.constrained)
        self.assertTrue(np.all(f[:,2] >= -1e-6))
        self.assertTrue(np.all(np.abs(f[:,:2]).sum(axis=1) <= .4*f[:,2]+1e-6))
        self.assertTrue(np.all(r.torques >= self.lower-1e-6))
        self.assertTrue(np.all(r.torques <= self.upper+1e-6))

    def test_gain_stabilizes_double_integrator(self):
        A = np.array([[1., .002], [0., 1.]])
        B = np.array([[.002**2/2], [.002]])
        K = discrete_lqr(A,B,[.05,.5],[5.])
        self.assertLess(np.max(np.abs(np.linalg.eigvals(A-B@K))),1)

    def test_rejects_nonfinite_inputs(self):
        with self.assertRaises(ValueError):
            self.allocate([0,0,float("nan"),0,0,0])


if __name__ == "__main__":
    unittest.main()
