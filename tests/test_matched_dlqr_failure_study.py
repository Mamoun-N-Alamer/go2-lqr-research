import unittest

import numpy as np

from experiments.matched_dlqr_failure_study import (CASE_NAMES, CASES, CONTROLLERS, DT, EVENTS,
                                                    FEET, LATE_EVENTS, base_margin, find_events, first_time, frozen_gains,
                                                    growing_oscillation, simulate)
from experiments.body_pd_study import configuration
from experiments.lqr_v3_validation import ValidationCase
from simulation.push_test import load_model, push


class EventTests(unittest.TestCase):
    def test_first_time_ignores_short_periods(self):
        t = np.arange(1, 41) * DT
        mask = np.zeros(40, dtype=bool)
        mask[3:6] = mask[20:32] = True
        self.assertAlmostEqual(first_time(t, mask), t[3])
        self.assertAlmostEqual(first_time(t, mask, 0.02), t[20])
        self.assertIsNone(first_time(t, np.zeros(40, dtype=bool)))

    def test_growing_and_decaying_oscillations(self):
        t = np.arange(1, 1001) * DT
        wave = np.sin(2 * np.pi * 5 * t)
        onset = growing_oscillation(t, np.exp(t) * wave)
        self.assertAlmostEqual(onset, 0.15, delta=0.011)
        self.assertIsNone(growing_oscillation(t, 5 * np.exp(-t) * wave))
        self.assertIsNone(growing_oscillation(t, 0.05 * np.exp(t) * wave))

    def test_events_ignore_samples_before_the_push(self):
        def sample(i):
            row = dict(time_s=i * DT, relative_roll_deg=0.0, relative_pitch_deg=0.0, contacts=4,
                       scaled_wrench_residual=0.0, requested_max_torque_fraction=0.2,
                       applied_max_torque_fraction=0.2,
                       base_x_m=0.0, base_y_m=-0.1)
            for f in FEET:
                row |= {f"{f}_normal_contact_N": 37.0, f"{f}_x_m": 0.0, f"{f}_y_m": 0.0}
            return row
        rows = [sample(i) for i in range(-10, 60)]
        rows[2]["contacts"] = 0
        for row in rows[40:]:
            row.update(contacts=2, FL_x_m=0.02)
        events = find_events(rows, "left", stopped=True)
        self.assertEqual(set(events), set(EVENTS + LATE_EVENTS))
        self.assertAlmostEqual(events["partial_contact"], 30 * DT)
        self.assertAlmostEqual(events["slip_10mm"], 30 * DT)
        self.assertAlmostEqual(events["stop"], 59 * DT)
        self.assertIsNone(events["applied_torque_99pct"])

    def test_base_margin_sign(self):
        feet = {"FR": (0.2, -0.1), "FL": (0.2, 0.1), "RR": (-0.2, -0.1), "RL": (-0.2, 0.1)}
        row = dict(base_x_m=0.0, base_y_m=0.0)
        for f, (x, y) in feet.items():
            row |= {f"{f}_x_m": x, f"{f}_y_m": y}
        for direction, distance in dict(forward=200, backward=200, left=100, right=100).items():
            self.assertAlmostEqual(base_margin([row], direction)[0], distance)
        self.assertAlmostEqual(base_margin([row | dict(base_y_m=-0.15)], "right")[0], -50)


class SimulationTests(unittest.TestCase):
    def test_cases_and_gains_are_the_archived_ones(self):
        self.assertEqual(tuple(CASES[n].name for n in CASE_NAMES), CASE_NAMES)
        matrices, radii = frozen_gains()
        self.assertEqual(set(matrices), set(CONTROLLERS.values()))
        self.assertTrue(all(r < 1 for r in radii.values()))

    def test_recording_does_not_change_the_simulation(self):
        matrices, radii = frozen_gains()
        case = ValidationCase("quick", "strong", "right", 450, 14)  # falls soon
        for label in CONTROLLERS.values():
            row, samples = simulate(case, label, matrices, radii)
            plain = push(load_model(), direction="right", force=450, delay=0.014, observe=12,
                         **configuration(label, matrices, radii))
            self.assertTrue(plain["fell"])
            for key in ("observed_time_s", "peak_deg", "effort", "final_height_error_mm"):
                self.assertEqual(row[key], plain[key])
            self.assertIn("body_vx_m_s", samples[-1])


if __name__ == "__main__":
    unittest.main()
