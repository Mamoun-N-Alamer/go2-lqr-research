import unittest

import numpy as np
from scipy.signal import cont2discrete

from controllers.dlqr_tuning import (PROFILES, candidate_gains, matched_metrics, riccati_scales,
                                     select_candidate)
from controllers.wrench_lqr import STATE_SCALE, WRENCH_SCALE, discrete_lqr


class DLQRTuningTests(unittest.TestCase):
    def setUp(self):
        A = np.zeros((12, 12))
        A[:6, 6:] = np.eye(6)
        A[6:, :6] = np.diag([0., 1., 2., 3., 4., 5.])
        B = np.vstack((np.zeros((6, 6)), np.diag([.1, .2, .3, 4., 2., 1.])))
        self.A, self.B, *_ = cont2discrete((A, B, np.eye(12), np.zeros((12, 6))), .002)

    def test_exact_cost_changes_and_no_global_mutation(self):
        q0 = STATE_SCALE.copy()
        r0 = WRENCH_SCALE.copy()
        r_v3 = r0.copy()
        r_v3[2] *= 4.
        q, r = riccati_scales(1., 1.)
        np.testing.assert_array_equal(q, q0)
        np.testing.assert_array_equal(r, r_v3)
        q, r = riccati_scales(1.5, 2.)
        np.testing.assert_allclose(q[:6]**-2, q0[:6]**-2)
        np.testing.assert_allclose(q[6:]**-2, 2. * q0[6:]**-2)
        np.testing.assert_allclose(r**-2, r_v3**-2 / 1.5**2)
        np.testing.assert_array_equal(STATE_SCALE, q0)
        np.testing.assert_array_equal(WRENCH_SCALE, r0)

    def test_six_distinct_stable_full_gains(self):
        gains, radii, weights = candidate_gains(self.A, self.B)
        self.assertEqual(len(gains), 6)
        self.assertEqual(set(gains), set(radii))
        for p in PROFILES:
            name = p.name
            self.assertEqual(gains[name].shape, (6, 12))
            self.assertLess(radii[name], 1.)
            np.testing.assert_allclose(gains[name], discrete_lqr(
                self.A, self.B, weights[name]["q_scale"], weights[name]["r_scale"]))
        for i, k in enumerate(gains):
            for other in list(gains)[i+1:]:
                self.assertFalse(np.allclose(gains[k], gains[other]))

    def test_invalid_weights_rejected(self):
        for x in (0., -1., float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                riccati_scales(x, 1.)
            with self.assertRaises(ValueError):
                riccati_scales(1., x)

    def rows(self):
        return [dict(name=name, controller=p.name, stage="dev", protocol_valid=True,
                     standing_again=True, survived=True, peak_deg=2.)
                for name in ("a", "b") for p in PROFILES]

    def test_invalid_or_incomplete_development_cannot_select(self):
        for mode in ("missing", "duplicate", "invalid", "validation"):
            rows = self.rows()
            if mode == "missing":
                rows.pop()
            elif mode == "duplicate":
                rows[-1] = rows[0]
            elif mode == "invalid":
                rows[-1]["protocol_valid"] = False
            elif mode == "validation":
                rows[-1]["stage"] = "val"
            with self.assertRaises(ValueError):
                select_candidate(rows, ("a", "b"))

    def test_standing_counts_precede_peak_and_ties_use_declared_order(self):
        rows = self.rows()
        winner, scores = select_candidate(rows, ("a", "b"))
        self.assertEqual(winner, PROFILES[0].name)
        rows[0].update(standing_again=False, survived=False, peak_deg=.01)
        winner, _ = select_candidate(rows, ("a", "b"))
        self.assertEqual(winner, PROFILES[1].name)
        rows[2]["peak_deg"] = 1.
        winner, _ = select_candidate(rows, ("a", "b"))
        self.assertEqual(winner, PROFILES[2].name)


    def test_metrics_only_match_valid_complete_standing_pairs(self):
        def sample(name, controller, height, **extra):
            return dict(name=name, controller=controller, protocol_valid=True,
                        standing_again=True, completed=True, peak_deg=2.,
                        final_height_error_mm=height, final_pitch_deg=-1.,
                        rms_torque_Nm=4.) | extra
        rows = [sample("good", "lqr", -8.), sample("good", "pd", 4.),
                sample("fall", "lqr", 0., standing_again=False),
                sample("fall", "pd", 3.),
                sample("short", "lqr", 0., completed=False),
                sample("short", "pd", 3.),
                sample("invalid", "lqr", 0., protocol_valid=False),
                sample("invalid", "pd", 3.),
                sample("missing", "lqr", 0., rms_torque_Nm=None),
                sample("missing", "pd", 3.)]
        result = matched_metrics(rows, "lqr", "pd")
        self.assertEqual(result["matched_standing_complete_cases"], 1)
        self.assertEqual(result["cases"], ["good"])
        self.assertEqual(result["means"]["lqr"]["final_height_error_mm"], 8.)
        self.assertEqual(result["means"]["pd"]["final_height_error_mm"], 4.)


if __name__ == "__main__":
    unittest.main()
