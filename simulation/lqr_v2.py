"""TEST, not approved: LQR version 2. Simulation only.

This file can be removed if the team does not approve it. Version 1 does not use it.

Version 2 has the same gains as version 1, with two changes:

contact:  plan forces only for the feet on the ground. A lifted leg returns to
          its standing joint angles, so that it is ready to land.
relative: measure the horizontal position from the centre of the feet, not from
          a fixed place on the floor.

A third change was tried and left out:
vertical: keep the planned vertical force close to the requested one. It helps
          version 1, but lowers the push limit once "relative" is on.

Each change can be switched on alone. With all of them off, the controller is
version 1. Like version 1, it reads the exact body state from the simulator.
It also reads which feet touch the ground.
"""
import mujoco
import numpy as np
from scipy.optimize import LinearConstraint, minimize

from controllers.wrench_lqr import WRENCH_SCALE, grasp_matrix
from controllers.qp_diagnostics import ForcePlanError
from models.standing_model import contact_jacobian
from simulation.lqr_standing import WrenchLQR
from simulation.pd_standing import FEET
from simulation.push_test import motor_utilization

CHANGES = ("contact", "vertical", "relative")
VERSION_2 = ("contact", "relative")
VERTICAL_WEIGHT = 10.0   # times the version 1 weight on vertical force error
SWING_KP, SWING_KD = 30.0, 1.0  # N m/rad, N m s/rad, for a lifted leg
REGULARIZATION = 1e-4    # same as version 1


def plan_forces(wrench, feet, J, bias, lower, upper, mu, reference, stance, vertical_weight, *,
                stance_only_bounds=False):
    """Forces (4, 3) for the feet in `stance`; the other feet get zero.

    Same cost and limits as version 1: friction pyramid, feet only push, and
    torques within the motor limits. In the opt-in corrected formulation,
    constrain stance motors only after checking that the active contact
    Jacobian has no coupling into swing motors. The caller still clips all
    twelve commanded torques, including swing PD. Legacy remains the default.
    Returns (forces, constrained).
    """
    forces = np.zeros((4, 3))
    if not stance.any():
        return forces, False
    weight = 1.0 / WRENCH_SCALE
    weight[2] *= vertical_weight
    use = np.repeat(stance, 3)
    F = grasp_matrix(feet)[:, use] * weight[:, None]
    J = J[use]
    count = int(stance.sum())
    # Share the nominal support between the feet that are left.
    reference = reference.reshape(4, 3)[stance].ravel() * 4 / count
    H = F.T @ F + REGULARIZATION * np.eye(3 * count)
    b = F.T @ (wrench * weight) + REGULARIZATION * reference
    cone = np.array([[1, 1, -mu], [1, -1, -mu], [-1, 1, -mu], [-1, -1, -mu], [0, 0, -1]])
    # Feet on separate Go2 legs have disjoint joint columns. A stance force
    # cannot change a lifted leg's bias torque; a negative bound on a zero
    # row would make the allocation infeasible. Swing PD is clipped separately.
    motor_mask = use if stance_only_bounds else np.ones(12, dtype=bool)
    if stance_only_bounds and np.any(np.abs(J[:, ~use]) > 1e-10):
        raise ValueError("active contact Jacobian couples to a swing motor; cannot drop its constraint")
    J_bounds = J[:, motor_mask]
    C = np.vstack([np.kron(np.eye(count), cone), J_bounds.T, -J_bounds.T])
    limit = np.concatenate([np.zeros(5 * count),
                            (bias - lower)[motor_mask], (upper - bias)[motor_mask]])
    f = np.linalg.solve(H, b)
    constrained = bool(np.any(C @ f > limit + 1e-8))
    if constrained:
        result = minimize(lambda x: 0.5 * x @ H @ x - b @ x, reference,
                          jac=lambda x: H @ x - b, method="SLSQP",
                          constraints=[LinearConstraint(C, -np.inf, limit)],
                          options={"ftol": 1e-10, "maxiter": 250})
        f = result.x
        if not result.success or not np.all(np.isfinite(f)) or np.max(C @ f - limit) > 1e-6:
            raise ForcePlanError(f"force plan failed: {result.message}", H=H, b=b, C=C,
                                 limit=limit, x0=reference, candidate=f,
                                 stance=stance, wrench=wrench, feet=feet, J=J,
                                 bias=bias, lower=lower, upper=upper, mu=mu,
                                 motor_constraint_mask=motor_mask,
                                 solver_status=result.status,
                                 solver_success=result.success)
    forces[stance] = f.reshape(count, 3)
    return forces, constrained


class WrenchLQR2(WrenchLQR):
    def __init__(self, model, data, changes=VERSION_2, *, stance_only_bounds=False):
        super().__init__(model, data)
        unknown = set(changes) - set(CHANGES)
        if unknown:
            raise ValueError(f"unknown changes: {sorted(unknown)}")
        self.changes = frozenset(changes)
        self.stance_only_bounds = bool(stance_only_bounds)
        self.foot_ids = [model.geom(foot).id for foot in FEET]
        self.qadr = np.array([model.jnt_qposadr[model.actuator_trnid[a, 0]] for a in self.act])
        self.q_ref = data.qpos[self.qadr].copy()
        self.offset = (self.p0 - self.feet().mean(axis=0))[:2]
        self.swing_saturated_samples = 0

    def feet(self):
        """Lowest point of each foot (4, 3)."""
        return np.array([self.data.geom_xpos[i] - [0, 0, self.model.geom_size[i, 0]]
                         for i in self.foot_ids])

    def touching(self):
        """Which feet touch the ground (4)."""
        world = {int(g) for c in self.data.contact for g in (c.geom1, c.geom2)
                 if 0 in self.model.geom_bodyid[[c.geom1, c.geom2]]}
        return np.array([i in world for i in self.foot_ids])

    def state(self):
        x = super().state()
        if "relative" in self.changes:
            x[:2] = (self.point() - self.feet().mean(axis=0))[:2] - self.offset
        return x

    def feedback_state(self):
        """Body feedback; the default remains the original exact simulated state."""
        return self.state()

    def command(self):
        if not self.changes:
            return super().command()
        mujoco.mj_forward(self.model, self.data)
        p, x, feet = self.point(), self.feedback_state(), self.feet()
        wrench = self.w0 - self.K @ x
        J = contact_jacobian(self.model, self.data, feet)[:, self.vadr]
        bias = self.data.qfrc_bias[self.vadr]
        stance = self.touching() if "contact" in self.changes else np.ones(4, dtype=bool)
        forces, constrained = plan_forces(
            wrench, feet - p, J, bias, self.lower, self.upper, self.params.foot_friction,
            self.f0, stance, VERTICAL_WEIGHT if "vertical" in self.changes else 1.0,
            stance_only_bounds=self.stance_only_bounds)
        torque = bias - J.T @ forces.ravel()
        swing = np.repeat(~stance, 3)
        torque[swing] += (SWING_KP * (self.q_ref - self.data.qpos[self.qadr])
                          - SWING_KD * self.data.qvel[self.vadr])[swing]
        self.constrained_steps += int(constrained)
        achieved = grasp_matrix(feet - p) @ forces.ravel()
        self.max_wrench_error = max(self.max_wrench_error, float(np.linalg.norm(
            (achieved - wrench) / WRENCH_SCALE)))
        self.last_planned_forces = forces.copy()
        self.last_desired_wrench = wrench.copy()
        self.last_achieved_wrench = achieved.copy()
        self.last_stance = stance.copy()
        limited = np.clip(torque, self.lower, self.upper)
        self.swing_saturated_samples += int(np.count_nonzero(swing & (limited != torque)))
        self.max_torque_fraction = max(self.max_torque_fraction,
                                       float(np.max(motor_utilization(limited, self.lower, self.upper))))
        return torque, limited


    def diagnostics(self):
        return super().diagnostics() | {"swing_saturated_samples": self.swing_saturated_samples,
                                        "stance_only_bounds": self.stance_only_bounds}


def lqr2(changes=VERSION_2):
    """Controller factory for simulation.push_test.push."""
    return lambda model, data: WrenchLQR2(model, data, changes)

