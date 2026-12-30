import unittest
import numpy as np

from controllers.dlqi import CAP, E, baseline_gain, bounded_integral, design
from controllers.standing_kalman import StandingKalman, observability_rank
from experiments.lqi_kalman_linear import nominal, trial
from simulation.dlqi_standing import WrenchLQI


class TestDLQI(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.A,cls.B,cls.C,cls.dt,_ = nominal()
        cls.d = design(cls.A,cls.B,cls.dt)

    def test_design(self):
        d = self.d
        self.assertEqual(d.Kx.shape,(6,12))
        self.assertEqual(d.Ki.shape,(6,3))
        np.testing.assert_allclose(d.A[12:,:12],self.dt*E)
        np.testing.assert_allclose(d.B[12:],0)
        self.assertLess(d.radius,1)
        self.assertFalse(np.allclose(d.Kx,baseline_gain(self.A,self.B)))

    def test_constant_wrench_equilibrium(self):
        d = self.d
        K = np.hstack((d.Kx,d.Ki))
        disturbance = np.array([0,0,-49.05,0,-4.905,0.])
        x = np.linalg.solve(np.eye(15)-d.A+d.B@K,d.B@disturbance)
        np.testing.assert_allclose(E@x[:12],0,atol=1e-12)

    def test_cap(self):
        xi,capped = bounded_integral(np.zeros(3),np.full(12,1e6),self.d.Ki,self.dt)
        self.assertTrue(capped)
        self.assertTrue(np.all(np.abs(self.d.Ki@xi)<=CAP+1e-10))

    def test_wrapper(self):
        class Fake:
            def __init__(self):
                self.w0=np.array([0,0,149.17,0,0,0.])
                self.constrained_steps=0
                self.last_stance=np.ones(4,dtype=bool)
                self.K=np.zeros((6,12))
                self.restrict=False
            def state(self):
                return np.full(12,.01)
            def command(self):
                self.seen=self.w0.copy()
                self.constrained_steps += self.restrict
                return np.zeros(12),np.zeros(12)
        f=Fake()
        a=WrenchLQI(f,self.d,self.dt)
        support=f.w0.copy()
        a.command()
        np.testing.assert_allclose(a.xi,.01*self.dt)
        xi=a.xi.copy()
        f.restrict=True
        a.command()
        np.testing.assert_allclose(a.xi,xi)
        np.testing.assert_allclose(f.seen,support-self.d.Ki@xi)
        np.testing.assert_allclose(f.w0,support)
        self.assertEqual(a.paused_steps,1)

    def test_observability(self):
        self.assertEqual(observability_rank(self.A,self.C),12)
        self.assertEqual(observability_rank(self.A,self.C[:6]),10)

    def test_kalman_covariance(self):
        k=StandingKalman(self.A,self.B,self.C)
        for _ in range(100):
            k.predict(np.zeros(6))
            k.correct(np.zeros(30))
        np.testing.assert_allclose(k.x,0)
        np.testing.assert_allclose(k.P,k.P.T,atol=1e-12)
        self.assertGreaterEqual(min(np.linalg.eigvalsh(k.P)),0)
        with self.assertRaises(ValueError):
            k.correct(np.full(30,np.nan))

    def test_estimated_feedback_linear(self):
        _,r=trial(self.A,self.B,self.C,self.dt,baseline_gain(self.A,self.B),self.d,"dlqi_estimated")
        self.assertLess(abs(r["late_height_mm"]),.2)
        self.assertLess(abs(r["late_pitch_deg"]),.1)
        self.assertLess(r["late_pitch_estimation_rmse_deg"],r["late_raw_pitch_rmse_deg"])


if __name__ == "__main__":
    unittest.main()
