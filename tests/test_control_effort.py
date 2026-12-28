import csv
import tempfile
import unittest
from pathlib import Path

from experiments.control_effort import LQR, PD, SOURCE, change, load_pairs, rms_torque


class TestControlEffort(unittest.TestCase):
    def test_rms_torque_of_constant_torque(self):
        # 12 motors at 3 N m for 4 s
        self.assertAlmostEqual(rms_torque(12 * 3**2 * 4, 4), 3)

    def test_recorded_cases_are_all_used_or_excluded(self):
        pairs, excluded = load_pairs()
        self.assertEqual((len(pairs), len(excluded)), (35, 10))

    def test_pairs_contain_only_complete_runs(self):
        for pair in load_pairs()[0].values():
            for row in pair.values():
                self.assertEqual(row["completed"], "True")
                self.assertEqual(float(row["observed_time_s"]), 4.0)

    def test_change_is_relative_to_pd(self):
        self.assertAlmostEqual(change({PD: {"effort": "200"}, LQR: {"effort": "250"}}), 25)

    def test_missing_controller_is_an_error(self):
        with open(SOURCE, newline="") as file:
            rows = list(csv.DictReader(file))
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "cases.csv"
            with open(path, "w", newline="") as file:
                writer = csv.DictWriter(file, rows[0].keys())
                writer.writeheader()
                writer.writerows(rows[1:])
            with self.assertRaises(ValueError):
                load_pairs(path)


if __name__ == "__main__":
    unittest.main()
