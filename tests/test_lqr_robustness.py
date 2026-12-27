import math
import unittest

try:
    import mujoco
except ImportError:
    raise unittest.SkipTest("MuJoCo not installed")

from models.go2_params import GO2_XML
from simulation.pd_standing import SCENE
if not SCENE.exists() or not GO2_XML.exists():
    raise unittest.SkipTest("Unitree Go2 model checkout required")

from simulation.lqr_robustness import QUICK, run_case, scenarios


class TestRobustnessBench(unittest.TestCase):
    def test_scenario_counts(self):
        self.assertEqual(len(scenarios()), 4)
        self.assertEqual(len(scenarios(True)), 45)

    def test_shared_metrics(self):
        for controller in ("pd+gravity", "lqr"):
            with self.subTest(controller=controller):
                row = run_case(QUICK[0], controller)
                self.assertEqual(row["status"], "tilt_recovered")
                self.assertTrue(row["completed"])
                self.assertEqual(row["observed_time_s"], 4.0)
                self.assertIn(row["minimum_foot_contacts"], range(5))
                self.assertGreaterEqual(row["postpush_contact_loss_s"], 0.)
                self.assertLessEqual(row["postpush_contact_loss_s"], 4.)
                self.assertAlmostEqual(
                    row["final_height_error_mm"],
                    1000*(row["final_base_z_m"] - row["nominal_base_z_m"])
                )

    def test_fall_not_reported_as_complete_recovery(self):
        row = run_case(QUICK[1], "pd+gravity")
        self.assertEqual(row["status"], "fall")
        self.assertFalse(row["completed"])
        self.assertTrue(math.isinf(row["recovery_s"]))
        self.assertLess(row["observed_time_s"], 4.)

    def test_v1_payload_check_has_absolute_pose_metrics(self):
        row = run_case(QUICK[2], "lqr")
        self.assertEqual(row["status"], "tilt_recovered")
        self.assertLess(row["peak_deg"], 1.)
        self.assertTrue(math.isfinite(row["prepush_height_error_mm"]))
        self.assertTrue(math.isfinite(row["final_height_error_mm"]))
        self.assertTrue(math.isfinite(row["final_pitch_deg"]))
