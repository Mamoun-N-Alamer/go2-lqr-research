"""Causal Kalman body-feedback loop, shared by simulated exact/estimated trials.

This module has no MuJoCo or hardware dependencies. The sensor reader, plant
command and evaluation truth are distinct; there is no truth fallback if an
estimated state is absent or invalid.
"""
from contextlib import contextmanager, nullcontext

import numpy as np

from controllers.standing_kalman import MEAS_STD, StandingKalman


def finite_vector(value, length, name):
    value = np.asarray(value, dtype=float)
    if value.shape != (length,) or not np.all(np.isfinite(value)):
        raise ValueError(f"{name}: expected {length} finite components")
    return value.copy()


class EstimatePort:
    """Make exactly one estimate available for both feedback calls in a command."""
    def __init__(self):
        self._estimate = None

    @contextmanager
    def bind(self, estimate):
        if self._estimate is not None:
            raise RuntimeError("an estimated feedback sample is already bound")
        self._estimate = finite_vector(estimate, 12, "feedback estimate")
        try:
            yield
        finally:
            self._estimate = None

    def read(self):
        if self._estimate is None:
            raise RuntimeError("estimated feedback requires a current sensor update")
        return self._estimate.copy()


class KalmanFeedbackLoop:
    """Opt-in estimate routing around the existing WrenchLQI.

    The exact-state comparator also runs the same filter in shadow mode.
    The previous allocated wrench is only a proxy for the physical input.
    Zero torque delay is required by the experiment using this class.
    """
    def __init__(self, controller, A, B, C, measure, *, port=None,
                 seed=42, noise_scale=1.0):
        if np.shape(C) != (30, 12):
            raise ValueError("this screen requires IMU and all 24 motor channels")
        if not np.isfinite(noise_scale) or noise_scale < 0:
            raise ValueError("noise scale must be nonnegative and finite")
        self.controller = controller
        self.filter = StandingKalman(A, B, C)
        self.measure = measure
        self.port = port
        self.rng = np.random.default_rng(seed)
        self.noise_scale = float(noise_scale)
        self.support = finite_vector(controller.w0, 6, "support wrench")
        self.previous_u = None
        self.samples = []

    def __getattr__(self, name):
        if name == "controller":
            raise AttributeError(name)
        return getattr(self.controller, name)

    def command(self):
        inner = self.controller
        y = finite_vector(self.measure(), 30, "sensor observation")
        y += self.rng.normal(0., self.noise_scale * MEAS_STD)
        previous = self.previous_u
        # At t=0 the zero-mean filter has no previous control input.
        with np.errstate(over="raise", invalid="raise"):
            if previous is not None:
                self.filter.predict(previous)
            estimate = finite_vector(self.filter.correct(y), 12, "Kalman estimate")
        if not np.all(np.isfinite(self.filter.P)):
            raise RuntimeError("nonfinite Kalman covariance")
        xi_before = inner.xi.copy()
        # Hold one corrected sample for both the wrench and integral update.
        # The estimated path must never substitute simulator truth here.
        with self.port.bind(estimate) if self.port is not None else nullcontext():
            requested, torque = inner.command()

        # Evaluation only, after the command. This value does not enter the
        # estimator, estimated feedback, or the previous-input prediction.
        truth = finite_vector(inner.state(), 12, "evaluation truth")
        planned = finite_vector(inner.last_achieved_wrench, 6, "allocated wrench")
        self.previous_u = planned - self.support
        self.samples.append(dict(
            time_s=float(inner.data.time),
            contacts=int(np.sum(inner.last_stance)),
            truth=truth, estimate=estimate.copy(), measurement=y.copy(),
            feedback=estimate.copy() if self.port is not None else truth.copy(),
            prediction_u=None if previous is None else previous.copy(),
            allocated_wrench=planned, xi_before=xi_before, xi_after=inner.xi.copy(),
            command_clipped=bool(np.any(np.asarray(requested) != np.asarray(torque))),
        ))
        return requested, torque

    def diagnostics(self):
        return self.controller.diagnostics() | {
            "feedback_source": "kalman" if self.port is not None else "exact",
            "estimator_updates": len(self.samples),
            "sensor_noise_scale": self.noise_scale,
        }
