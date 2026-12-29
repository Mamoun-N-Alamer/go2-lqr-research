"""DRAFT, not approved: integral action on height, roll and pitch. Simulation only.

This adds one term to a finished body controller (V3 LQR or body PD):

    wrench = support - K * state - Ki * (sum of error x time step),   Ki = Kp / Ti

The controller keeps its own gains, force plan, swing legs and torque limits.
This is not LQI: the Riccati equation is not solved again, so Ki is not optimal.
"""
import math

import numpy as np

from simulation.push_test import DT

AXES = np.array([2, 3, 4])           # height, roll and pitch in the state and the wrench
CAP = np.array([120.0, 15.0, 15.0])  # N, N m, N m


class IntegralAction:
    """Wrap a body controller. Everything except `command` and `diagnostics` is passed on."""

    def __init__(self, controller, ti):
        if not (math.isfinite(ti) and ti > 0):
            raise ValueError("the integral time must be positive")
        self.controller, self.ti = controller, float(ti)
        self.support = controller.w0.copy()
        self.ki = np.array([controller.K[i, i] for i in AXES]) / ti
        if not np.all(self.ki > 0):
            raise ValueError("the height, roll and pitch gains must be positive")
        self.error_sum = np.zeros(3)  # m s, rad s, rad s
        self.paused_steps = self.capped_steps = 0

    def __getattr__(self, name):
        if name == "controller":  # not set yet, so do not look it up on itself
            raise AttributeError(name)
        return getattr(self.controller, name)

    def integral_wrench(self):
        return self.ki * self.error_sum

    def command(self):
        """The usual command, with the integral wrench added to the support wrench."""
        inner = self.controller
        limited_before = inner.constrained_steps
        inner.w0 = self.support.copy()
        inner.w0[AXES] -= self.integral_wrench()
        try:
            requested, torque = inner.command()
        finally:
            inner.w0 = self.support.copy()
        free = (np.all(inner.last_stance) and inner.constrained_steps == limited_before
                and np.array_equal(requested, torque))
        if free:
            total = self.error_sum + inner.state()[AXES] * DT
            limit = CAP / self.ki
            self.capped_steps += int(np.any(np.abs(total) > limit))
            self.error_sum = np.clip(total, -limit, limit)
        else:
            self.paused_steps += 1
        return requested, torque

    def diagnostics(self):
        force, roll, pitch = -self.integral_wrench()
        return self.controller.diagnostics() | {
            "integral_time_s": self.ti, "integral_paused_steps": self.paused_steps,
            "integral_capped_steps": self.capped_steps, "integral_force_N": float(force),
            "integral_roll_Nm": float(roll), "integral_pitch_Nm": float(pitch)}


def with_integral(factory, ti):
    """Controller factory for simulation.push_test.push."""
    return lambda model, data: IntegralAction(factory(model, data), ti)
