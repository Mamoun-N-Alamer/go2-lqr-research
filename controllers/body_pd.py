"""Diagonal body-wrench PD ablation of a 6-by-12 state feedback gain."""
import numpy as np


def diagonal_body_gain(full_gain):
    """Keep matching pose and velocity coefficients, remove cross-axis terms.

    State: [dp_x, dp_y, dp_z, roll, pitch, yaw, vx, vy, vz, wx, wy, wz].
    Wrench: [Fx, Fy, Fz, Mx, My, Mz]. Returns a new 6-by-12 matrix.
    The original gain is not mutated. Gains are inherited, not PD-optimized.
    """
    gain = np.asarray(full_gain, dtype=float)
    if gain.shape != (6, 12) or not np.isfinite(gain).all():
        raise ValueError("expected a finite 6-by-12 gain")
    return np.hstack((np.diag(np.diag(gain[:, :6])),
                      np.diag(np.diag(gain[:, 6:]))))
