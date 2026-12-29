"""Regression checks for the local-response metrics and projected damping math."""
import unittest

import numpy as np
try:
    import mujoco  # noqa: F401
except ImportError:
    raise unittest.SkipTest("MuJoCo not installed")

from experiments.delay_response_study import paired_response
from models.delay_damping_audit import projected_damping, damped_matrix, discretize
from simulation.push_test import DT


def trace(duration, roll=0., pitch=0., height=0.):
    return [dict(time_s=i*DT, roll_deg=roll, pitch_deg=pitch, height_error_mm=height)
            for i in range(1, round(duration/DT)+1)]


class TestDelayResponseStudy(unittest.TestCase):
    def test_power_preserved(self):
        N = np.arange(18., dtype=float).reshape(3, 6) / 10.
        d = np.array([.5, 2., 3.])
        v = np.linspace(-1., 1., 6)
        D = projected_damping(N, d)
        np.testing.assert_allclose(v @ D @ v, np.sum(d*(N@v)**2))
        np.testing.assert_allclose(D, D.T)
        self.assertGreaterEqual(np.linalg.eigvalsh(D).min(), -1e-12)

    def test_damping_block_only_and_zero_damping(self):
        A = np.zeros((12, 12))
        A[:6, 6:] = np.eye(6)
        M = np.diag(np.arange(1.,7.))
        D = 2*np.eye(6)
        B = np.vstack((np.zeros((6,6)), np.eye(6)))
        changed = damped_matrix(A, M, D)
        np.testing.assert_allclose(changed[6:, 6:], -np.linalg.solve(M,D))
        np.testing.assert_array_equal(changed[:6], A[:6])
        original = discretize(A,B,DT)
        undamped = discretize(damped_matrix(A,M,0*D),B,DT)
        np.testing.assert_array_equal(original[0], undamped[0])
        np.testing.assert_array_equal(original[1], undamped[1])
        np.testing.assert_array_equal(A[6:,6:], 0*D)

    def test_no_extrapolation(self):
        r = paired_response(trace(12), trace(.5, roll=.2))
        self.assertFalse(r["full_paired_window"])
        self.assertNotIn("paired_late_tilt_rms_deg", r)
        self.assertNotIn("paired_early_tilt_rms_deg", r)
        self.assertAlmostEqual(r["paired_peak_tilt_deg"], .2)
        self.assertAlmostEqual(r["shared_duration_s"], .5)

    def test_complete_pair_removes_common_bias(self):
        r = paired_response(trace(12,roll=3.,pitch=4.,height=-8.),
                            trace(12,roll=3.3,pitch=4.4,height=-9.))
        self.assertTrue(r["full_paired_window"])
        self.assertAlmostEqual(r["paired_peak_tilt_deg"], .4)
        self.assertAlmostEqual(r["paired_peak_height_mm"], 1.)
        self.assertAlmostEqual(r["paired_early_tilt_rms_deg"], .5)
        self.assertAlmostEqual(r["paired_late_tilt_rms_deg"], .5)

    def test_empty_pair(self):
        self.assertEqual(paired_response([],trace(1))["shared_samples"],0)


if __name__ == "__main__":
    unittest.main()
