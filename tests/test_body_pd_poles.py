import unittest

import numpy as np
from scipy.signal import cont2discrete

from controllers.body_pd_poles import axis_pd_gain, development_score


class PolePDTests(unittest.TestCase):
    def setUp(self):
        self.A = np.zeros((12, 12))
        self.A[:6, 6:] = np.eye(6)
        self.A[6:, :6] = np.diag([0., 1., 2., 3., 4., 5.])
        self.B = np.vstack((np.zeros((6, 6)), np.diag([.1, .2, .3, 4., 2., 1.])))
        self.omega = np.arange(10., 16.)

    def test_exact_discrete_targets_and_diagonal_structure(self):
        for zeta in (.8, 1.1):
            K = axis_pd_gain(self.A, self.B, .002, self.omega, zeta)
            self.assertEqual(K.shape, (6, 12))
            for i, omega in enumerate(self.omega):
                idx = [i, i + 6]
                self.assertTrue(np.all(K[i, [j for j in range(12) if j not in idx]] == 0))
                ad, bd, *_ = cont2discrete((self.A[np.ix_(idx, idx)],
                    self.B[idx, i:i+1], np.eye(2), np.zeros((2, 1))), .002)
                got = np.linalg.eigvals(ad - bd @ K[i, idx].reshape(1, 2))
                target = np.exp(np.roots([1., 2*zeta*omega, omega**2])*.002)
                np.testing.assert_allclose(np.sort_complex(got), np.sort_complex(target),
                                           rtol=1e-8, atol=1e-8)

    def test_invalid_inputs_rejected(self):
        for dt in (0., -1., float("nan")):
            with self.assertRaises(ValueError):
                axis_pd_gain(self.A, self.B, dt, self.omega, .8)

    def test_fallen_run_cannot_win_with_small_or_missing_peak(self):
        good = [dict(standing_again=True, survived=True, peak_deg=3.)]
        bad = [dict(standing_again=False, survived=False, peak_deg=.01)]
        self.assertLess(development_score(good), development_score(bad))
        self.assertEqual(development_score(bad)[2], 40.)
        self.assertEqual(development_score([dict(standing_again=False, survived=False)])[2], 40.)

    def test_same_success_counts_lower_peak_wins(self):
        low = [dict(standing_again=True, survived=True, peak_deg=1.)]
        high = [dict(standing_again=True, survived=True, peak_deg=2.)]
        self.assertLess(development_score(low), development_score(high))


if __name__ == "__main__":
    unittest.main()
