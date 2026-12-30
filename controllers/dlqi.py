"""Discrete LQI for the nominal planted-feet body-wrench model (simulation)."""
from dataclasses import dataclass
import numpy as np
from scipy.linalg import solve_discrete_are

AXES = np.array([2, 3, 4])  # height, roll, pitch
E = np.eye(12)[AXES]
STATE_SCALE = np.repeat([.02, .05, .2, .5], 3)
V3_WRENCH_SCALE = np.array([30., 30., 120., 5., 5., 5.])
INTEGRAL_SCALE = STATE_SCALE[AXES] * 1.0  # m*s, rad*s, rad*s; fixed, not tuned
CAP = np.array([30., 30., 120., 15., 15., 5.])


@dataclass(frozen=True)
class Design:
    Kx: np.ndarray
    Ki: np.ndarray
    A: np.ndarray
    B: np.ndarray
    radius: float


def design(A, B, dt):
    """xi[k+1] = xi[k] + dt*E*x[k]; u[k] = -Kx*x[k] - Ki*xi[k]."""
    if A.shape != (12, 12) or B.shape != (12, 6) or not np.isfinite(dt) or dt <= 0:
        raise ValueError("expected 12 states, 6 inputs and positive dt")
    aa = np.block([[A, np.zeros((12, 3))], [dt*E, np.eye(3)]])
    ba = np.vstack((B, np.zeros((3, 6))))
    Q = np.diag(np.r_[STATE_SCALE, INTEGRAL_SCALE] ** -2)
    R = np.diag(V3_WRENCH_SCALE ** -2)
    P = solve_discrete_are(aa, ba, Q, R)
    K = np.linalg.solve(R + ba.T @ P @ ba, ba.T @ P @ aa)
    radius = float(np.max(np.abs(np.linalg.eigvals(aa-ba@K))))
    if not radius < 1:
        raise ValueError("augmented closed loop not Schur stable")
    return Design(K[:, :12], K[:, 12:], aa, ba, radius)


def baseline_gain(A, B):
    Q, R = np.diag(STATE_SCALE**-2), np.diag(V3_WRENCH_SCALE**-2)
    P = solve_discrete_are(A, B, Q, R)
    return np.linalg.solve(R+B.T@P@B, B.T@P@A)


def bounded_integral(xi, x, Ki, dt):
    """Project proposed integrator along its ray to bound every wrench component."""
    proposed = xi + dt * (E @ x)
    ratio = max(1., float(np.max(np.abs(Ki @ proposed)/CAP)))
    return proposed / ratio, ratio > 1.
