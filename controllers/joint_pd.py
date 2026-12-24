"""Pure, bounded joint-space PD law (SI units)."""
import numpy as np


def joint_pd(q, dq, q_ref, kp, kd, lower, upper, feedforward=None):
    """Return requested PD torque and torque clipped to the actuator limits.

    The reference is constant: desired joint velocity is zero.
    An optional feedforward torque is added before clipping.
    All vectors use the same joint order.
    """
    if feedforward is None:
        feedforward = np.zeros(np.shape(q))
    q, dq, q_ref, lower, upper, feedforward = (
        np.asarray(v, dtype=float) for v in (q, dq, q_ref, lower, upper, feedforward)
    )
    if q.ndim != 1 or not all(v.shape == q.shape
                              for v in (dq, q_ref, lower, upper, feedforward)):
        raise ValueError("joint vectors must be one-dimensional and have matching shapes")
    kp, kd = float(kp), float(kd)
    if not all(np.isfinite(v).all() for v in (q, dq, q_ref, lower, upper, feedforward, kp, kd)):
        raise ValueError("non-finite PD input")
    if kp < 0 or kd < 0 or np.any(lower >= upper):
        raise ValueError("invalid gains or actuator limits")
    requested = kp * (q_ref - q) - kd * dq + feedforward
    if not np.isfinite(requested).all():
        raise ValueError("non-finite requested torque")
    return requested, np.clip(requested, lower, upper)
