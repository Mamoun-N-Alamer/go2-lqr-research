"""Research diagnostics regression checks; no hardware."""
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from controllers.qp_diagnostics import ForcePlanError
from experiments.qp_replay import inspect_qp, replay
from models.delay_audit import delayed_radius

try:
    import mujoco
except ImportError:
    mujoco = None

class TestQPDiagnostics(unittest.TestCase):
    def test_feasible_negative_force(self):
        H, b, C, limit = np.eye(1), np.zeros(1), np.array([[1.], [-1.]]), np.array([-1., 2.])
        result = inspect_qp(H, b, C, limit, np.zeros(1), np.zeros(1))
        self.assertEqual(result["feasibility_status"], 0)
        self.assertLessEqual(result["feasible_point_violation"], 1e-6)
        self.assertGreater(result["initial_violation"], 0.)
        self.assertLessEqual(result["feasible_start_slsqp_violation"], 1e-6)

    def test_inconsistent_constraints(self):
        result = inspect_qp(np.eye(1), np.zeros(1), np.array([[1.], [-1.]]),
                            np.array([-1., -1.]), np.zeros(1), np.zeros(1))
        self.assertEqual(result["feasibility_status"], 2)
        self.assertNotIn("feasible_start_slsqp_status", result)

    def test_capture_roundtrip_no_overwrite(self):
        error = ForcePlanError("line search", H=np.eye(1), b=np.zeros(1),
                               C=np.array([[1.], [-1.]]), limit=np.ones(2),
                               x0=np.zeros(1), candidate=np.ones(1))
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "qp_failure.npz"
            error.save(path, case="unit")
            info = replay(path)
            self.assertEqual(info["case"], "unit")
            self.assertEqual(info["feasibility_status"], 0)
            with self.assertRaises(FileExistsError):
                error.save(path)

    def test_delayed_radius_matches_direct_augmented_model(self):
        A, B, K = np.array([[1.]]), np.array([[1.]]), np.array([[.5]])
        self.assertAlmostEqual(delayed_radius(A, B, K, 0), .5)
        self.assertAlmostEqual(delayed_radius(A, B, K, 1), np.sqrt(.5))


@unittest.skipIf(mujoco is None, "MuJoCo not installed")
class TestSimulationDiagnostics(unittest.TestCase):
    def test_wrapped_yaw(self):
        from simulation.push_test import wrapped_yaw_error_deg
        self.assertAlmostEqual(wrapped_yaw_error_deg(*np.radians([-179., 179.])), 2.)

    def test_partial_contact_not_zero_contact(self):
        from experiments.research_diagnostics import trace_summary
        samples = [dict(time_s=.002*(i+1), contacts=n, nonfoot_world_contacts=int(i==3))
                   for i, n in enumerate([4, 3, 0, 0, 2, 0])]
        info = trace_summary(samples)
        self.assertAlmostEqual(info["trace_partial_contact_s"], .010)
        self.assertAlmostEqual(info["trace_zero_foot_contact_s"], .006)
        self.assertAlmostEqual(info["trace_max_continuous_zero_foot_contact_s"], .004)
        self.assertAlmostEqual(info["trace_nonfoot_world_contact_s"], .002)

    def test_real_foot_contact_normal_force(self):
        from simulation.push_test import world_contact_detail
        from test_lqr_v3_validation import contact_scene
        model = contact_scene()
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        forces, nonfoot = world_contact_detail(model, data)
        self.assertEqual(forces.shape, (4,))
        self.assertGreater(forces.sum(), 0.)
        self.assertEqual(nonfoot, 0)

    def test_v2_failure_keeps_exact_qp(self):
        from simulation import lqr_v2
        response = SimpleNamespace(success=False, x=np.zeros(12), status=8,
                                   message="Positive directional derivative for linesearch")
        with patch.object(lqr_v2, "minimize", return_value=response):
            with self.assertRaises(ForcePlanError) as found:
                lqr_v2.plan_forces(np.array([0.,0.,-500.,0.,0.,0.]), np.zeros((4,3)),
                                   np.zeros((12,12)), np.zeros(12), -np.ones(12), np.ones(12),
                                   .4, np.zeros(12), np.ones(4,dtype=bool), 1.)
        self.assertEqual(found.exception.arrays["H"].shape, (12,12))
        self.assertEqual(found.exception.arrays["C"].shape, (44,12))
        self.assertEqual(found.exception.arrays["solver_status"], 8)
        self.assertIn("line", str(found.exception))

    def test_v1_failure_keeps_exact_qp(self):
        from controllers import wrench_lqr
        response = SimpleNamespace(success=False, x=np.zeros(12), status=8, message="line search")
        with patch.object(wrench_lqr, "minimize", return_value=response):
            with self.assertRaises(ForcePlanError) as found:
                wrench_lqr.allocate_wrench(np.array([0.,0.,-500.,0.,0.,0.]), np.zeros((4,3)),
                                           np.zeros((12,12)), np.zeros(12),
                                           -np.ones(12), np.ones(12), .4, np.zeros(12))
        self.assertEqual(found.exception.arrays["H"].shape, (12,12))
        self.assertEqual(found.exception.arrays["solver_status"], 8)


if __name__ == "__main__":
    unittest.main()
