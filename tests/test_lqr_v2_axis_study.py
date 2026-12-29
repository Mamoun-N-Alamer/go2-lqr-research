"""Unit checks of the matched axis-selection screen."""
import unittest
from unittest.mock import patch

import numpy as np
try:
    import mujoco  # noqa: F401
except ImportError:
    raise unittest.SkipTest("MuJoCo not installed")

from controllers.wrench_lqr import STATE_SCALE, WRENCH_SCALE
from experiments import lqr_v2_axis_study as study
from experiments.lqr_v2_gain_study import QUICK


class TestAxisStudy(unittest.TestCase):
    def test_scales_and_penalties(self):
        q, r = study.axis_scales((1, 1, 4))
        np.testing.assert_array_equal(q, STATE_SCALE)
        np.testing.assert_array_equal(r, [30, 30, 120, 5, 5, 5])
        np.testing.assert_allclose(r ** -2 / WRENCH_SCALE ** -2,
                                   [1, 1, 1/16, 1, 1, 1])
        q[:] = 0
        r[:] = 0
        np.testing.assert_array_equal(STATE_SCALE, np.repeat([.02, .05, .2, .5], 3))
        np.testing.assert_array_equal(WRENCH_SCALE, [30, 30, 30, 5, 5, 5])
        for factors in ((1, 4), (0, 1, 4), (1, np.nan, 4)):
            with self.assertRaises(ValueError):
                study.axis_scales(factors)

    def test_protocols(self):
        self.assertEqual(study.CASES[:len(QUICK)], QUICK)
        keys = {(c.direction, c.force_N, c.delay_ms, c.payload_kg, c.payload_x_m)
                for c in study.CASES}
        self.assertEqual(len(keys), len(study.CASES))
        sweep = {c.delay_ms for c in study.CASES if c.payload_kg == 5
                 and c.payload_x_m == 0 and c.force_N == 60 and c.direction == "left"}
        self.assertEqual(sweep, {10, 16, 20, 22, 24, 26, 28, 30})
        self.assertEqual(len(study.CASES) * len(study.PROFILES), 80)

    def test_pd_reference_gains(self):
        self.assertEqual(study.options(study.PROFILES[0]),
                         dict(gravity=True, kp=80., kd=2.))
        self.assertEqual(study.options(study.PROFILES[1]),
                         dict(gravity=True, kp=60., kd=2.))

    def test_original_v2_keeps_gain(self):
        with patch.object(study, "WrenchLQR2") as ctor, patch.object(study, "discrete_lqr") as gain:
            model, data = object(), object()
            ctrl = study.controller_factory(study.PROFILES[2])(model, data)
            ctor.assert_called_once_with(model, data, study.VERSION_2)
            self.assertIs(ctrl, ctor.return_value)
            gain.assert_not_called()

    def test_tuned_v2_recomputes_gain_with_selected_scales(self):
        with patch.object(study, "WrenchLQR2"), patch.object(study, "standing_model") as model, \
                patch.object(study, "discrete_lqr", return_value=np.zeros((6, 12))) as gain:
            sys = model.return_value.discretize.return_value
            sys.A, sys.B = np.eye(12) * .9, np.zeros((12, 6))
            for profile, scales in ((study.PROFILES[3], [120, 120, 120, 5, 5, 5]),
                                    (study.PROFILES[4], [30, 30, 120, 5, 5, 5])):
                ctrl = study.controller_factory(profile)(object(), object())
                np.testing.assert_array_equal(gain.call_args.args[2], STATE_SCALE)
                np.testing.assert_array_equal(gain.call_args.args[3], scales)
                self.assertAlmostEqual(ctrl.radius, .9)

    def test_failure_not_scored_as_standing(self):
        result = dict(fell=True, completed=False, rattling=False, peak_deg=0.,
                      final_roll_deg=0., final_pitch_deg=0., final_height_error_mm=0.)
        with patch.object(study, "load_model"), patch.object(study, "push", return_value=result):
            row = study.run_case(study.CASES[0], study.PROFILES[0])
        self.assertEqual(row["status"], "fall")
        self.assertFalse(row["standing_again"])
        self.assertFalse(row["survived"])
        self.assertNotIn("peak_deg", row)

    def test_controller_stop_not_scored_as_standing(self):
        with patch.object(study, "load_model"), patch.object(study, "push", side_effect=RuntimeError("test")):
            row = study.run_case(study.CASES[0], study.PROFILES[4])
        self.assertEqual(row["status"], "controller_stop")
        self.assertFalse(row["standing_again"])
        self.assertFalse(row["survived"])


if __name__ == "__main__":
    unittest.main()
