"""Opt-in true LQI wrapper for the existing constrained V3 simulation."""
import numpy as np
from controllers.dlqi import bounded_integral


class WrenchLQI:
    def __init__(self, controller, design, dt):
        self.controller = controller
        self.design = design
        self.dt = dt
        self.support = controller.w0.copy()
        self.xi = np.zeros(3)
        self.paused_steps = self.capped_steps = 0
        controller.K = design.Kx.copy()

    def __getattr__(self, name):
        if name == "controller":
            raise AttributeError(name)
        return getattr(self.controller, name)

    def command(self):
        inner = self.controller
        before = inner.constrained_steps
        inner.w0 = self.support - self.design.Ki @ self.xi
        try:
            requested, torque = inner.command()
        finally:
            inner.w0 = self.support.copy()
        if (np.all(inner.last_stance) and inner.constrained_steps == before
                and np.array_equal(requested, torque)):
            # Use the same feedback source as the wrench. Exact-state controllers
            # without the optional hook preserve their original behavior.
            feedback = getattr(inner, "feedback_state", inner.state)()
            self.xi, capped = bounded_integral(self.xi, feedback, self.design.Ki, self.dt)
            self.capped_steps += int(capped)
        else:
            self.paused_steps += 1
        return requested, torque

    def diagnostics(self):
        d = self.controller.diagnostics()
        d.pop("lqr_radius", None)
        return d | {"lqi_augmented_radius": self.design.radius,
                    "integral_paused_steps": self.paused_steps,
                    "integral_capped_steps": self.capped_steps,
                    **{f"integral_{a}": float(v) for a, v in
                       zip(("fx", "fy", "fz", "mx", "my", "mz"), -self.design.Ki @ self.xi)}}
