"""Opt-in contact-QP correction; synthetic counterexamples, no hardware."""
import unittest
from unittest.mock import patch

import numpy as np
try:
    import mujoco  # noqa: F401
except ImportError:
    raise unittest.SkipTest("MuJoCo not installed")

from controllers.qp_diagnostics import ForcePlanError
from experiments import lqr_v2_axis_study as axis
from simulation.lqr_v2 import plan_forces


def problem(stance):
    feet = np.array([[.2,-.14,-.25],[.2,.14,-.25],[-.2,-.14,-.25],[-.2,.14,-.25]])
    return (np.array([0.,0.,150.,0.,0.,0.]), feet, .1*np.eye(12),
            np.zeros(12), -23.7*np.ones(12), 23.7*np.ones(12),
            .4, np.tile([0.,0.,37.5],4), np.array(stance,bool), 1.)


class TestStanceBoundsCorrection(unittest.TestCase):
    def test_inactive_negative_zero_row_does_not_block_stance(self):
        args = problem([True, False, False, False])
        args[3][10] = 24.0  # lifted rear-left thigh; no contact Jacobian column
        with self.assertRaises(ForcePlanError):
            plan_forces(*args)
        forces, _ = plan_forces(*args, stance_only_bounds=True)
        tau = args[3] - args[2].T @ forces.ravel()
        np.testing.assert_array_equal(forces[1:], 0.)
        self.assertTrue(np.all(np.abs(tau[:3]) <= 23.7+1e-6))
        self.assertGreater(tau[10], 23.7)  # outside planner; final swing command is clipped

    def test_all_feet_results_identical(self):
        args = problem([True, True, True, True])
        a = plan_forces(*args)
        b = plan_forces(*args, stance_only_bounds=True)
        np.testing.assert_array_equal(a[0], b[0])
        self.assertEqual(a[1], b[1])

    def test_coupled_swing_motor_refused(self):
        args = problem([True, False, False, False])
        args[2][0, 4] = .05
        with self.assertRaisesRegex(ValueError, "couples"):
            plan_forces(*args, stance_only_bounds=True)

    def test_impossible_active_constraint_still_fails(self):
        args = problem([True, False, False, False])
        args[2][:3, 1] = 0.
        args[3][1] = 24.
        with self.assertRaises(ForcePlanError):
            plan_forces(*args, stance_only_bounds=True)

    def test_no_contacts_returns_zero(self):
        args = problem([False, False, False, False])
        f, constrained = plan_forces(*args, stance_only_bounds=True)
        np.testing.assert_array_equal(f, 0.)
        self.assertFalse(constrained)

    def test_option_is_not_default(self):
        profile = axis.PROFILES[2]
        with patch.object(axis, "WrenchLQR2") as ctor:
            axis.controller_factory(profile)(object(), object())
            self.assertNotIn("stance_only_bounds", ctor.call_args.kwargs)
            axis.controller_factory(profile, stance_only_bounds=True)(object(), object())
            self.assertEqual(ctor.call_args.kwargs, {"stance_only_bounds": True})


if __name__ == "__main__":
    unittest.main()
