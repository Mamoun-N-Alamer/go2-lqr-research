import unittest

import numpy as np

try:
    import mujoco  # noqa: F401
except ImportError:
    raise unittest.SkipTest("MuJoCo not installed")

from controllers.wrench_lqr import STATE_SCALE, WRENCH_SCALE
from experiments.gain_tuning import (
    BASELINE, LQR, PD, SETTINGS, TUNING, UNSEEN, at_edge, choose, finalists, limit_of,
    lqr_scales
)


def rows(good, tilt=1.0):
    return [{"status": "tilt_recovered" if i < good else "fall", "peak_deg": tilt}
            for i in range(6)]


class TestGainTuning(unittest.TestCase):
    def test_baseline_is_one_of_the_settings(self):
        for controller in (PD, LQR):
            self.assertIn(BASELINE[controller], SETTINGS[controller])

    def test_unseen_cases_are_not_used_for_tuning(self):
        self.assertFalse(set(TUNING) & set(UNSEEN))
        self.assertEqual(len(set(UNSEEN)), 30)

    def test_only_the_named_weight_changes(self):
        state, inputs = lqr_scales(("roll and pitch", 0.5))
        np.testing.assert_allclose(state / STATE_SCALE, [1, 1, 1, .5, .5, 1] + [1] * 6)
        np.testing.assert_allclose(inputs, WRENCH_SCALE)
        np.testing.assert_allclose(lqr_scales(BASELINE[LQR])[0], STATE_SCALE)

    def test_rule_keeps_the_most_recovered(self):
        self.assertEqual(finalists({"a": rows(5), "b": rows(6), "c": rows(6)}), ["b", "c"])

    def test_rule_takes_lowest_tilt_within_one_step_of_the_best_limit(self):
        tuning = {"a": rows(6, 1.0), "b": rows(6, 0.5), "c": rows(6, 0.1)}
        self.assertEqual(choose(tuning, {"a": 200, "b": 180, "c": 160}), "b")

    def test_limit_is_the_last_force_that_passed(self):
        good = {"force_N": 140.0, "status": "tilt_recovered", "final_roll_deg": 0.0,
                "final_pitch_deg": 0.0, "final_height_error_mm": 0.0}
        self.assertEqual(limit_of([good]), 140)
        self.assertEqual(limit_of([good, good | {"force_N": 160.0, "status": "fall"}]), 140)

    def test_edge_of_the_tested_range_is_detected(self):
        self.assertTrue(at_edge(LQR, "force scale x4"))
        self.assertFalse(at_edge(LQR, "force scale x2"))
        self.assertFalse(at_edge(PD, "Kp=60, Kd=2"))
        self.assertTrue(at_edge(PD, "Kp=60, Kd=1"))


if __name__ == "__main__":
    unittest.main()
