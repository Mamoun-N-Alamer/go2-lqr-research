"""Discrete body-wrench LQR and constrained contact-force allocation (simulation only)."""
from dataclasses import dataclass
import numpy as np
from scipy.linalg import solve_discrete_are
from scipy.optimize import LinearConstraint, minimize
from controllers.qp_diagnostics import ForcePlanError

STATE_SCALE = np.repeat([0.02, 0.05, 0.2, 0.5], 3)
WRENCH_SCALE = np.repeat([30.0, 5.0], 3)


def discrete_lqr(A, B, q_scale=STATE_SCALE, r_scale=WRENCH_SCALE):
    """Return the gain for u = -K x, with the same scales as Noor's trial LQR."""
    Q = np.diag(np.asarray(q_scale, dtype=float) ** -2)
    R = np.diag(np.asarray(r_scale, dtype=float) ** -2)
    P = solve_discrete_are(A, B, Q, R)
    return np.linalg.solve(R + B.T @ P @ B, B.T @ P @ A)


def grasp_matrix(feet):
    """World-frame foot force -> body wrench about the specified reference point."""
    feet = np.asarray(feet, dtype=float).reshape(4, 3)
    def cross_matrix(r):
        x, y, z = r
        return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.vstack([np.tile(np.eye(3), 4), np.hstack([cross_matrix(r) for r in feet])])


@dataclass(frozen=True)
class Allocation:
    forces: np.ndarray
    torques: np.ndarray
    achieved_wrench: np.ndarray
    constrained: bool


def allocate_wrench(wrench, feet, J, bias, lower, upper, mu, reference, warm=None):
    """Allocate a feasible approximate wrench on 4 planted feet.

    J: (12,12), contact velocity from joint velocity, world coordinates.
    tau = bias - J.T @ f. Enforce each normal force >= 0, conservative
    friction pyramid |fx|+|fy| <= mu*fz, and individual joint torque bounds.
    Optimize weighted wrench tracking, with small force-reference regularization.
    Never silently return an infeasible allocation.
    """
    wrench = np.asarray(wrench, dtype=float)
    J = np.asarray(J, dtype=float).reshape(12, 12)
    bias, lower, upper, reference = (np.asarray(v, dtype=float).reshape(12)
                                     for v in (bias, lower, upper, reference))
    G = grasp_matrix(feet)
    if not all(np.all(np.isfinite(v)) for v in
               (wrench, G, J, bias, lower, upper, reference)) or not np.isfinite(mu) or mu <= 0:
        raise ValueError("nonfinite data or invalid friction")
    if wrench.shape != (6,) or np.any(lower >= upper):
        raise ValueError("invalid wrench or torque bounds")
    W = 1.0 / WRENCH_SCALE
    # Minimize 0.5 ||W(Gf-w)||^2 + 0.5 reg ||f-reference||^2.
    F = G * W[:, None]
    d = wrench * W
    reg = 1e-4
    H = F.T @ F + reg * np.eye(12)
    b = F.T @ d + reg * reference
    rows = []
    for i in range(4):
        for sx, sy in ((1, 1), (1, -1), (-1, 1), (-1, -1)):
            row = np.zeros(12)
            row[3*i:3*i+3] = (sx, sy, -mu)
            rows.append(row)
        row = np.zeros(12)
        row[3*i+2] = -1
        rows.append(row)
    C = np.vstack([rows, J.T, -J.T])
    limit = np.r_[np.zeros(len(rows)), bias-lower, upper-bias]
    f = np.linalg.solve(H, b)
    constrained = bool(np.any(C @ f > limit + 1e-8))
    if constrained:
        x0 = reference if warm is None else np.asarray(warm, dtype=float).reshape(12)
        result = minimize(lambda x: 0.5*x@H@x-b@x, x0,
                          jac=lambda x: H@x-b, method="SLSQP",
                          constraints=[LinearConstraint(C, -np.inf, limit)],
                          options={"ftol": 1e-10, "maxiter": 250})
        if not result.success:
            raise ForcePlanError(f"force allocation failed: {result.message}", H=H, b=b, C=C,
                                 limit=limit, x0=x0, candidate=result.x,
                                 stance=np.ones(4, dtype=bool), wrench=wrench, feet=feet,
                                 J=J, bias=bias, lower=lower, upper=upper, mu=mu,
                                 solver_status=result.status, solver_success=result.success)
        f = result.x
    if not np.all(np.isfinite(f)) or np.max(C @ f-limit) > 1e-6:
        raise ForcePlanError("force allocation result violated bounds or was nonfinite",
                             H=H, b=b, C=C, limit=limit,
                             x0=x0 if constrained else reference, candidate=f,
                             stance=np.ones(4, dtype=bool), wrench=wrench, feet=feet,
                             J=J, bias=bias, lower=lower, upper=upper, mu=mu)
    tau = bias - J.T @ f
    return Allocation(f, tau, G @ f, constrained)

