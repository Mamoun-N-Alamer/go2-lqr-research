"""Unit checks of the 2 x 2 LQR study; no hardware."""
import unittest
from unittest.mock import patch

import numpy as np
try:
    import mujoco  # noqa: F401
except ImportError:
    raise unittest.SkipTest("MuJoCo not installed")

from controllers.wrench_lqr import STATE_SCALE, WRENCH_SCALE
from experiments.gain_tuning import lqr_scales
from experiments import lqr_v2_gain_study as study


class TestLQRGainStudy(unittest.TestCase):
    def test_four_independent_variants(self):
        self.assertEqual({(v.architecture, v.force_scale) for v in study.VARIANTS},
                         {("v1", 1.), ("v1", 4.), ("v2", 1.), ("v2", 4.)})

    def test_cases_are_unique(self):
        for full in (False, True):
            cases = study.cases(full)
            keys = {(c.direction, c.force_N, c.delay_ms, c.payload_kg, c.payload_x_m)
                    for c in cases}
            self.assertEqual(len(cases), len(keys))
        self.assertEqual(len(study.cases()), 10)
        self.assertEqual(len(study.cases(True)), 96)

    def test_tuning_does_not_mutate_scales(self):
        q, r = lqr_scales(("force", 4.))
        np.testing.assert_array_equal(q, STATE_SCALE)
        np.testing.assert_array_equal(r[:3], WRENCH_SCALE[:3] * 4)
        np.testing.assert_array_equal(r[3:], WRENCH_SCALE[3:])
        np.testing.assert_array_equal(WRENCH_SCALE, [30, 30, 30, 5, 5, 5])

    def test_baselines_leave_gains_alone(self):
        model, data = object(), object()
        for i, name in ((0, "WrenchLQR"), (2, "WrenchLQR2")):
            with patch.object(study, name) as ctor, patch.object(study, "discrete_lqr") as gain:
                ctrl = study.controller_factory(study.VARIANTS[i])(model, data)
                self.assertIs(ctrl, ctor.return_value)
                gain.assert_not_called()

    def test_tilt_recovery_does_not_imply_standing(self):
        # Deliberately use a synthetic result, not a simulated measurement.
        result = {"fell": False, "completed": True, "rattling": False,
                  "recovery_s": 0., "prepush_base_z_m": .27, "peak_deg": .2,
                  "final_roll_deg": 0., "final_pitch_deg": 0.,
                  "final_height_error_mm": -33.}
        with patch.object(study, "load_model"), patch.object(study, "push", return_value=result):
            row = study.run_case(study.QUICK[0], study.VARIANTS[0])
        self.assertTrue(row["survived"])
        self.assertFalse(row["standing_again"])
        self.assertEqual(row["status"], "tilt_recovered")

    def test_controller_stop_is_not_success(self):
        with patch.object(study, "load_model"), patch.object(
                study, "push", side_effect=RuntimeError("force plan failed")):
            row = study.run_case(study.QUICK[0], study.VARIANTS[0])
        self.assertEqual(row["status"], "controller_stop")
        self.assertFalse(row["standing_again"])
        self.assertFalse(row["survived"])


if __name__ == "__main__":
    unittest.main()
