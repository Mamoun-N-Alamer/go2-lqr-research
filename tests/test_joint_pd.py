import unittest
import numpy as np
from controllers.joint_pd import joint_pd


class TestJointPD(unittest.TestCase):
    def test_zero_error(self):
        requested, torque = joint_pd([1], [0], [1], 50, 3.5, [-10], [10])
        np.testing.assert_allclose(requested, [0])
        np.testing.assert_allclose(torque, [0])

    def test_restoring_sign_and_damping(self):
        requested, torque = joint_pd([0, 1], [1, -1], [1, 0], 10, 2, [-20, -20], [20, 20])
        np.testing.assert_allclose(requested, [8, -8])
        np.testing.assert_allclose(torque, [8, -8])

    def test_saturation(self):
        requested, torque = joint_pd([0, 3], [0, 0], [3, 0], 10, 1, [-5, -7], [6, 8])
        np.testing.assert_allclose(requested, [30, -30])
        np.testing.assert_allclose(torque, [6, -7])

    def test_feedforward_is_added_before_clipping(self):
        requested, torque = joint_pd([0, 0], [0, 0], [0, 1], 10, 1, [-5, -5], [5, 5], [3, -20])
        np.testing.assert_allclose(requested, [3, -10])
        np.testing.assert_allclose(torque, [3, -5])
        with self.assertRaises(ValueError):
            joint_pd([0], [0], [0], 1, 1, [-1], [1], [0, 0])

    def test_invalid_input(self):
        for args in (([float("nan")], [0], [0], 1, 1, [-1], [1]),
                     ([0], [0, 0], [0], 1, 1, [-1], [1]),
                     ([0], [0], [0], -1, 1, [-1], [1]),
                     ([0], [0], [0], 1, 1, [1], [-1])):
            with self.subTest(args=args), self.assertRaises(ValueError):
                joint_pd(*args)


if __name__ == "__main__":
    unittest.main()
