"""Pure regression tests for causal feedback and the frozen screen; no MuJoCo."""
from types import SimpleNamespace
import unittest

import numpy as np

from controllers.dlqi import E, design
from controllers.estimated_feedback import EstimatePort, KalmanFeedbackLoop
from experiments.kalman_feedback_study import CASES, MODES, nominal_gate, observer_metrics
from experiments.lqi_kalman_linear import nominal
from simulation.dlqi_standing import WrenchLQI


class FakeBody:
    """A minimal command mimics the actual feedback hook and allocation metadata."""
    def __init__(self, port=None, truth=None):
        self.port = port
        self.truth = np.zeros(12) if truth is None else np.array(truth, dtype=float)
        self.K = np.zeros((6, 12))
        self.w0 = np.array([0., 0., 149.17, 0., 0., 0.])
        self.last_stance = np.ones(4, dtype=bool)
        self.constrained_steps = 0
        self.data = SimpleNamespace(time=0.)
        self.clip = False
        self.restrict = False
        self.state_calls = 0

    def state(self):
        self.state_calls += 1
        return self.truth.copy()

    def feedback_state(self):
        return self.port.read() if self.port is not None else self.state()

    def command(self):
        self.seen = self.feedback_state()
        self.last_achieved_wrench = self.w0 - self.K @ self.seen
        self.constrained_steps += self.restrict
        requested = np.r_[self.last_achieved_wrench, np.zeros(6)]
        applied = requested.copy()
        if self.clip:
            applied[0] += .01
        return requested, applied

    def diagnostics(self):
        return {}


class TestEstimatedFeedback(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.A, cls.B, cls.C, cls.dt, _ = nominal()
        cls.d = design(cls.A, cls.B, cls.dt)

    def make_loop(self, estimated=True, truth=None, y=None, noise=0.):
        port = EstimatePort() if estimated else None
        body = FakeBody(port, truth)
        ctrl = WrenchLQI(body, self.d, self.dt)
        if y is None:
            y = self.C @ np.r_[.001, -.002, -.01, .01, -.02, .001, np.zeros(6)]
        loop = KalmanFeedbackLoop(ctrl, self.A, self.B, self.C, lambda: y.copy(),
                                  port=port, seed=42, noise_scale=noise)
        return loop, body, port

    def test_port_requires_fresh_finite_estimate(self):
        port = EstimatePort()
        with self.assertRaises(RuntimeError):
            port.read()
        with self.assertRaises(ValueError):
            with port.bind(np.full(12, np.nan)):
                pass
        with self.assertRaises(ValueError):
            with port.bind(np.zeros(11)):
                pass
        with self.assertRaisesRegex(RuntimeError, "test exception"):
            with port.bind(np.ones(12)):
                copy = port.read()
                copy[:] = 0
                np.testing.assert_allclose(port.read(), 1)
                with self.assertRaises(RuntimeError):
                    with port.bind(np.zeros(12)):
                        pass
                raise RuntimeError("test exception")
        with self.assertRaises(RuntimeError):
            port.read()

    def test_same_estimate_used_for_wrench_and_integral(self):
        loop, body, port = self.make_loop(truth=np.full(12, .5))
        requested, applied = loop.command()
        sample = loop.samples[0]
        np.testing.assert_allclose(body.seen, sample["estimate"])
        np.testing.assert_allclose(sample["feedback"], sample["estimate"])
        np.testing.assert_allclose(loop.controller.xi, self.dt * E @ sample["estimate"])
        np.testing.assert_allclose(requested[:6], loop.support - self.d.Kx @ sample["estimate"])
        np.testing.assert_allclose(requested, applied)
        # Truth is called once, after command, solely for evaluation.
        self.assertEqual(body.state_calls, 1)
        self.assertFalse(np.allclose(sample["truth"], sample["feedback"]))
        with self.assertRaises(RuntimeError):
            port.read()

    def test_estimate_unaffected_by_simulator_truth(self):
        low, _, _ = self.make_loop(truth=np.zeros(12))
        high, _, _ = self.make_loop(truth=np.full(12, 50.))
        for _ in range(4):
            u_low, _ = low.command()
            u_high, _ = high.command()
            np.testing.assert_allclose(u_low, u_high)
            np.testing.assert_allclose(low.controller.xi, high.controller.xi)
            np.testing.assert_allclose(low.filter.x, high.filter.x)
        self.assertFalse(np.allclose(low.samples[0]["truth"], high.samples[0]["truth"]))

    def test_previous_input_only_after_first_measurement(self):
        loop, body, _ = self.make_loop()
        loop.command()
        self.assertIsNone(loop.samples[0]["prediction_u"])
        previous = body.last_achieved_wrench - loop.support
        body.data.time += self.dt
        loop.command()
        np.testing.assert_allclose(loop.samples[1]["prediction_u"], previous)
        np.testing.assert_allclose(loop.previous_u, body.last_achieved_wrench-loop.support)

    def test_exact_feedback_is_unchanged_with_shadow_filter(self):
        truth = np.r_[0., 0., -.01, .01, -.02, 0., np.zeros(6)]
        loop, body, _ = self.make_loop(estimated=False, truth=truth, noise=1.)
        exact = WrenchLQI(FakeBody(truth=truth), self.d, self.dt)
        for _ in range(4):
            req, tor = loop.command()
            ref, ref_tor = exact.command()
            np.testing.assert_allclose(req, ref)
            np.testing.assert_allclose(tor, ref_tor)
            np.testing.assert_allclose(loop.controller.xi, exact.xi)
        np.testing.assert_allclose(loop.samples[-1]["feedback"], truth)

    def test_clipping_contact_and_allocator_pause_integrator(self):
        loop, body, _ = self.make_loop()
        loop.command()
        xi = loop.controller.xi.copy()
        body.clip = True
        loop.command()
        self.assertTrue(loop.samples[-1]["command_clipped"])
        np.testing.assert_allclose(loop.controller.xi, xi)
        body.clip = False
        body.last_stance[0] = False
        loop.command()
        np.testing.assert_allclose(loop.controller.xi, xi)
        body.last_stance[:] = True
        body.restrict = True
        loop.command()
        np.testing.assert_allclose(loop.controller.xi, xi)
        self.assertEqual(loop.controller.paused_steps, 3)

    def test_invalid_measurement_does_not_command(self):
        loop, body, port = self.make_loop(y=np.full(30, np.nan))
        with self.assertRaises(ValueError):
            loop.command()
        self.assertEqual(body.state_calls, 0)
        self.assertEqual(len(loop.samples), 0)
        self.assertIsNone(loop.previous_u)
        with self.assertRaises(RuntimeError):
            port.read()

    def test_seeded_noise_reproducible(self):
        a, _, _ = self.make_loop(noise=1.)
        b, _, _ = self.make_loop(noise=1.)
        for _ in range(3):
            a.command(); b.command()
            np.testing.assert_array_equal(a.samples[-1]["measurement"], b.samples[-1]["measurement"])

    def test_observer_rmse_reports_all_and_four_contact_separately(self):
        loop, body, _ = self.make_loop()
        body.data.time = 1.0
        loop.command()
        body.data.time = 2.0
        loop.command()
        body.last_stance[0] = False
        body.data.time = 2.002
        loop.command()
        metrics = observer_metrics(loop.samples, 2.)
        self.assertEqual(metrics["observer_post_samples"], 2)
        self.assertEqual(metrics["observer_post_four_contact_samples"], 1)
        self.assertEqual(metrics["observer_post_four_contact_fraction"], .5)
        self.assertIn("observer_post_z_rmse_mm", metrics)
        self.assertIn("observer_post4_z_rmse_mm", metrics)


class TestProtocol(unittest.TestCase):
    def rows(self):
        return [dict(name=c.name, stage=c.stage, controller=m,
                     standing_again=True, completed=True, dt_s=.002, observer_post_samples=6000,
                     late_abs_height_mm=1., late_abs_roll_deg=.1, late_abs_pitch_deg=.2,
                     observer_post_z_rmse_mm=1., observer_post_roll_rmse_deg=.1,
                     observer_post_pitch_rmse_deg=.1, observer_post_four_contact_fraction=1.)
                for c in CASES if c.stage == "nominal" for m in MODES]

    def test_gate_complete_nominal_matrix(self):
        rows = self.rows()
        self.assertTrue(nominal_gate(rows)["passed"])
        self.assertFalse(nominal_gate(rows[:-1])["evaluated"])
        self.assertFalse(nominal_gate(rows+[rows[0]])["evaluated"])
        self.assertFalse(nominal_gate([])["evaluated"])

    def test_gate_failure_not_hidden_by_survival(self):
        rows = self.rows()
        row = next(r for r in rows if r["controller"] == "dlqi_estimated")
        row["observer_post_four_contact_fraction"] = .5
        row["observer_post_pitch_rmse_deg"] = 2.
        gate = nominal_gate(rows)
        self.assertTrue(gate["evaluated"])
        self.assertFalse(gate["passed"])
        self.assertEqual(len(gate["failures"]), 2)

    def test_gate_rejects_nonfinite_or_missing_errors(self):
        rows = self.rows()
        row = next(r for r in rows if r["controller"] == "dlqi_estimated")
        row["late_abs_roll_deg"] = float("nan")
        row["late_abs_height_mm"] = None
        self.assertFalse(nominal_gate(rows)["passed"])


if __name__ == "__main__":
    unittest.main()
