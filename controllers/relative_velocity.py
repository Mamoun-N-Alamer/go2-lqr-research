"""Reference-consistency helpers for the experimental Go2 standing policy."""
import numpy as np


def foot_geometry_velocities(model, data, foot_ids, jacobian):
    """World linear velocities of four foot geom centers, shape (4, 3).

    The position reference uses the geom centers in x/y (subtracting a
    constant sphere radius in world z does not affect their horizontal rate).
    The supplied Jacobian function has the mj_jac signature. Kinematics must
    already be current; this function never advances or forwards the model.
    """
    if len(foot_ids) != 4:
        raise ValueError("expected all four fixed foot geometry IDs")
    velocities = np.empty((4, 3))
    for i, geom in enumerate(foot_ids):
        jp = np.zeros((3, model.nv))
        jr = np.zeros_like(jp)
        jacobian(model, data, jp, jr, data.geom_xpos[geom],
                 int(model.geom_bodyid[geom]))
        velocities[i] = jp @ data.qvel
    return velocities


def relative_horizontal_state(state, foot_velocities):
    """Copy the 12-state vector and change only vx, vy to relative rates.

    Relative horizontal position is body point minus the all-foot centroid
    minus its fixed initial offset. Its derivative is body velocity minus
    the mean of foot velocities. Do not change z or angular-rate feedback.
    """
    x = np.array(state, dtype=float, copy=True)
    v = np.asarray(foot_velocities, dtype=float)
    if x.shape != (12,) or v.shape != (4, 3):
        raise ValueError("expected state (12,) and foot velocities (4,3)")
    if not np.all(np.isfinite(x)) or not np.all(np.isfinite(v)):
        raise ValueError("nonfinite state or foot velocity")
    x[6:8] -= v.mean(axis=0)[:2]
    return x
