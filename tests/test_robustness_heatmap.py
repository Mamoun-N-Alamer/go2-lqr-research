import csv
import tempfile
import unittest
from pathlib import Path

from experiments.control_effort import LQR, PD, SOURCE
from experiments.robustness_heatmap import load_cases, outcome, recovered


class TestRobustnessHeatmap(unittest.TestCase):
    def test_all_expected_cases_are_present(self):
        self.assertEqual(len(load_cases()), 90)

    def test_missing_case_is_an_error(self):
        with open(SOURCE, newline="") as file:
            rows = list(csv.DictReader(file))
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "cases.csv"
            with open(path, "w", newline="") as file:
                writer = csv.DictWriter(file, rows[0].keys())
                writer.writeheader()
                writer.writerows(rows[1:])
            with self.assertRaisesRegex(ValueError, "missing cases"):
                load_cases(path)

    def test_falls_before_and_after_the_push_are_separate(self):
        self.assertEqual(outcome({"status": "fall", "prepush_base_z_m": ""}), "fall_before_push")
        self.assertEqual(outcome({"status": "fall", "prepush_base_z_m": "0.288"}), "fall")

    def test_unknown_status_is_an_error(self):
        with self.assertRaises(ValueError):
            outcome({"status": "", "prepush_base_z_m": "0.288"})

    def test_groups_add_up_to_the_total(self):
        cases = load_cases()
        for controller in (PD, LQR):
            groups = [recovered(cases, controller, delay=d) for d in (0, 10, 16, 20, 30)]
            self.assertEqual(tuple(map(sum, zip(*groups))), recovered(cases, controller))


if __name__ == "__main__":
    unittest.main()
