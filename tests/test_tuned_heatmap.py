import unittest

try:
    import mujoco  # noqa: F401
except ImportError:
    raise unittest.SkipTest("MuJoCo not installed")

from experiments.control_effort import PD
from experiments.tuned_heatmap import changes


class TestTunedHeatmap(unittest.TestCase):
    def test_changed_cases_are_listed_in_both_directions(self):
        def cases(*status):
            return {(0.0, 0.0, "left", float(i), PD): {"status": s, "prepush_base_z_m": "0.288"}
                    for i, s in enumerate(status)}

        before = cases("tilt_recovered", "fall", "tilt_recovered")
        after = cases("tilt_recovered", "tilt_recovered", "fall")
        better, worse = changes(before, after, PD)
        self.assertEqual([k[3] for k in better], [1.0])
        self.assertEqual([k[3] for k in worse], [2.0])


if __name__ == "__main__":
    unittest.main()
