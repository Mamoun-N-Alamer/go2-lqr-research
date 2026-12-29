import unittest

import numpy as np

from controllers.body_pd import diagonal_body_gain


class BodyPDGainTests(unittest.TestCase):
    def test_only_direct_pose_and_velocity_gains_survive(self):
        full = np.arange(1., 73.).reshape(6, 12)
        original = full.copy()
        result = diagonal_body_gain(full)
        expected = np.zeros((6, 12))
        for i in range(6):
            expected[i, i] = full[i, i]
            expected[i, i + 6] = full[i, i + 6]
        np.testing.assert_array_equal(result, expected)
        np.testing.assert_array_equal(full, original)

    def test_matches_six_independent_pd_actions(self):
        full = np.arange(1., 73.).reshape(6, 12)
        state = np.linspace(-.1, .1, 12)
        expected = np.array([-full[i, i] * state[i]
                             - full[i, i + 6] * state[i + 6] for i in range(6)])
        np.testing.assert_allclose(-diagonal_body_gain(full) @ state, expected)

    def test_diagonal_gain_is_unchanged(self):
        gain = np.hstack((np.diag([1., 2., 3., 4., 5., 6.]),
                          np.diag([2., 3., 4., 5., 6., 7.])))
        np.testing.assert_array_equal(diagonal_body_gain(gain), gain)

    def test_rejects_invalid_gain(self):
        for invalid in (np.eye(6), np.full((6, 12), np.nan)):
            with self.assertRaises(ValueError):
                diagonal_body_gain(invalid)


if __name__ == "__main__":
    unittest.main()
