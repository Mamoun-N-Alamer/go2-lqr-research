"""Print the results in sections 5 and 8 of standing_model_report.md.

Run from the repository root: python -m models.standing_analysis
Numerical analysis only: no simulation run, DDS or robot connection.
"""

import numpy as np
from scipy.linalg import solve_discrete_are, solve_discrete_lyapunov

from models.go2_params import load_params, nominal_state
from models.standing_model import (
    SAMPLE_TIME, body_inertia, contact_jacobian, grasp_matrix, mass_matrix,
    planted_motion, standing_model
)
from simulation.read_lowstate import JOINTS

HORIZON_STEPS = 250  # 0.5 s at the 2 ms sample time
RANK_TOLERANCE = 1e-8  # relative to the largest singular value

# Illustrative weights: a deviation or input of this size costs 1. Not tuned.
STATE_SCALE = np.repeat([0.02, 0.05, 0.2, 0.5], 3)  # m, rad, m/s, rad/s
INPUT_SCALE = np.repeat([30.0, 5.0], 3)             # N, N m


def print_equilibrium():
    model, data = nominal_state()
    p = load_params()
    forces = np.linalg.pinv(grasp_matrix(p.feet)) @ [0, 0, p.mass * p.gravity, 0, 0, 0]
    J = contact_jacobian(model, data, p.com + p.feet)
    dofs = [model.jnt_dofadr[model.joint(f"{j}_joint").id] for j in JOINTS]
    torques = (data.qfrc_bias - J.T @ forces)[dofs]
    print("\n=== Static equilibrium (FR, FL, RR, RL) ===")
    print("weight [N]:", p.mass * p.gravity)
    print("foot forces [N]:\n", forces.reshape(4, 3))
    print("hip, thigh, calf torques [N m]:\n", torques.reshape(4, 3))
    print("largest torque / limit:", np.abs(torques / p.torque_limits[:, 1]).max())


def print_inertia():
    model, data = nominal_state()
    motion = planted_motion(model, data, load_params())
    M = mass_matrix(model, data) - np.diag(model.dof_armature)
    rigid, planted = body_inertia("rigid")[0], body_inertia("planted")[0]
    print("\n=== Inertia at the CoM point (x y z roll pitch yaw) ===")
    print("rigid diagonal:             ", np.diag(rigid))
    print("planted diagonal:           ", np.diag(planted))
    print("planted without armature:   ", np.diag(motion.T @ M @ motion))
    print("planted vs rigid [%]:       ",
          100 * (np.diag(planted) / np.diag(rigid) - 1))


def effective_rank(matrix):
    s = np.linalg.svd(matrix, compute_uv=False)
    return int((s > RANK_TOLERANCE * s[0]).sum())


def print_system_properties():
    print("\n=== Eigenvalues, controllability, observability ===")
    for legs in ("rigid", "planted"):
        for inputs in ("wrench", "forces"):
            system = standing_model(inputs, legs)
            discrete = system.discretize()
            mu = np.linalg.eigvals(system.A[6:, :6]).real
            powers = [np.eye(12)]
            for _ in range(HORIZON_STEPS - 1):
                powers.append(discrete.A @ powers[-1])
            ranks = [
                effective_rank(np.hstack([P @ discrete.B for P in powers])),
                effective_rank(np.vstack([system.C @ P for P in powers])),
                effective_rank(np.vstack([system.C[:6] @ P for P in powers])),
            ]
            print(f"{legs}, {inputs}: unstable lambda [1/s] {np.sqrt(mu[mu > 1e-6])}, "
                  f"rank ctrb/obsv/obsv IMU only {ranks}")


def closed_loop_radius(plant, gain, delay):
    """Spectral radius with u[k] = -K x[k - delay]."""
    A, B = plant.A, plant.B
    if delay == 0:
        return np.abs(np.linalg.eigvals(A - B @ gain)).max()
    F = np.zeros((12 + 6 * delay,) * 2)
    F[:12, :12] = A
    F[:12, -6:] = B
    F[12:18, :12] = -gain
    F[18:, 12:-6] = np.eye(6 * (delay - 1))
    return np.abs(np.linalg.eigvals(F)).max()


def print_trial_lqr(max_delay=60):
    Q, R = np.diag(STATE_SCALE**-2), np.diag(INPUT_SCALE**-2)
    plant = standing_model("wrench", "planted").discretize()
    print("\n=== Trial LQR, always applied to the planted model ===")
    for legs in ("planted", "rigid"):
        d = standing_model("wrench", legs).discretize()
        P = solve_discrete_are(d.A, d.B, Q, R)
        K = np.linalg.solve(R + d.B.T @ P @ d.B, d.B.T @ P @ d.A)
        delay = 0
        while delay < max_delay and closed_loop_radius(plant, K, delay + 1) < 1:
            delay += 1
        S = solve_discrete_lyapunov((plant.A - plant.B @ K).T, Q + K.T @ R @ K)
        print(f"designed on {legs}: roll gains [y roll vy wx] {K[3, [1, 3, 7, 9]]}, "
              f"radius {closed_loop_radius(plant, K, 0):.5f}, "
              f"stable delay {1000 * delay * SAMPLE_TIME:g} ms, "
              f"cost {np.trace(S @ np.diag(STATE_SCALE**2)):.6g}")


if __name__ == "__main__":
    np.set_printoptions(precision=4, suppress=True, linewidth=120)
    print_equilibrium()
    print_inertia()
    print_system_properties()
    print_trial_lqr()
