"""Independent sampled body-PD gains from six nominal single-axis models."""
import numpy as np
from scipy.signal import cont2discrete, place_poles


def axis_pd_gain(A, B, dt, omega, zeta):
    """Design a diagonal 6-by-12 gain by discrete pole placement.

    For axis i retain only (pose_i, velocity_i, wrench_i) from the nominal
    continuous planted model. Choose continuous target roots of
    s^2 + 2*zeta*omega_i*s + omega_i^2, map them with exp(s*dt), and place
    the two poles in the exact ZOH-discretized isolated axis. The full
    coupled plant is NOT guaranteed to have these poles.
    """
    A, B = np.asarray(A, dtype=float), np.asarray(B, dtype=float)
    omega = np.asarray(omega, dtype=float)
    if (A.shape != (12, 12) or B.shape != (12, 6) or omega.shape != (6,)
            or not all(np.isfinite(v).all() for v in (A, B, omega))
            or not np.isfinite(dt) or dt <= 0 or not np.isfinite(zeta)
            or zeta <= 0 or np.any(omega <= 0)):
        raise ValueError("invalid nominal model or target pole parameters")
    if np.isclose(zeta, 1.):
        raise ValueError("use distinct targets for single-input pole placement")
    K = np.zeros((6, 12))
    for i, w in enumerate(omega):
        idx = [i, i + 6]
        axis_a = A[np.ix_(idx, idx)]
        axis_b = B[idx, i:i+1]
        ad, bd, *_ = cont2discrete((axis_a, axis_b, np.eye(2),
                                  np.zeros((2, 1))), dt)
        poles = np.exp(np.roots([1., 2*zeta*w, w*w]) * dt)
        gain = place_poles(ad, bd, poles).gain_matrix[0]
        K[i, idx] = gain
    return K


def development_score(rows):
    """Lexicographic objective: maximize standing, then survival, then
    minimize mean peak tilt; assign 40 deg to any unsuccessful standing
    outcome instead of comparing an early-truncated peak as a success.
    """
    if not rows:
        raise ValueError("empty development set")
    loss = [min(40., max(0., float(r["peak_deg"])))
            if r["standing_again"] and "peak_deg" in r
            and np.isfinite(r["peak_deg"]) else 40. for r in rows]
    return (-sum(bool(r["standing_again"]) for r in rows),
            -sum(bool(r["survived"]) for r in rows), float(np.mean(loss)))
