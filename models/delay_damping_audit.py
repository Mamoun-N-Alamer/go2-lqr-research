"""Fixed-gain, ideal wrench-delay sensitivity to nominal projected viscous damping."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.signal import cont2discrete

from controllers.wrench_lqr import STATE_SCALE, WRENCH_SCALE, discrete_lqr
from models.delay_audit import delayed_radius
from models.go2_params import load_params, nominal_state
from models.standing_model import mass_matrix, planted_motion, standing_model, SAMPLE_TIME


def projected_damping(motion, dof_damping):
    """D_eff = N^T diag(d) N: dissipated power in the reduced velocity coordinates."""
    motion, d = np.asarray(motion, float), np.asarray(dof_damping, float)
    if (motion.ndim != 2 or d.shape != (motion.shape[0],)
            or not np.all(np.isfinite(motion)) or not np.all(np.isfinite(d))
            or np.any(d < 0)):
        raise ValueError("invalid motion map or viscous damping")
    return motion.T @ (d[:, None] * motion)


def damped_matrix(A, inertia, damping):
    """Add physical damping to the acceleration/velocity block, not the feedback gain."""
    result = np.asarray(A, float).copy()
    if result.shape != (12, 12):
        raise ValueError("expected 12-state matrix")
    result[6:, 6:] -= np.linalg.solve(inertia, damping)
    return result


def discretize(A, B, dt):
    return cont2discrete((A, B, np.eye(A.shape[0]),
                          np.zeros((A.shape[0], B.shape[1]))), dt)[:2]


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True, help="new directory")
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    model, data = nominal_state()
    params = load_params()
    N = planted_motion(model, data, params)
    M = N.T @ mass_matrix(model, data) @ N
    D = projected_damping(N, model.dof_damping)
    nominal = standing_model("wrench", "planted")
    A0, B = nominal.A, nominal.B
    A1 = damped_matrix(A0, M, D)
    dt = SAMPLE_TIME
    Ad0, Bd0 = discretize(A0, B, dt)
    Ad1, Bd1 = discretize(A1, B, dt)
    scales = WRENCH_SCALE.copy()
    scales[2] *= 4.  # same frozen V3 candidate; do not redesign on the damped model
    K = discrete_lqr(Ad0, Bd0, STATE_SCALE, scales)
    rows = []
    for name, A, Bd in (("undamped", Ad0, Bd0), ("projected_viscous", Ad1, Bd1)):
        for steps in range(round(.042/dt)+1):
            rho = delayed_radius(A, Bd, K, steps)
            rows.append(dict(model=name, delay_ms=steps*dt*1000, radius=rho,
                             stable=rho < 1))
        first = next((r for r in rows if r["model"] == name and not r["stable"]), None)
        print(name, "first unstable grid point:", first or "none through 42 ms", flush=True)
    with (args.output / "radius.csv").open("x", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)
    matrices = dict(dt_s=dt, nominal_dof_damping=model.dof_damping.tolist(),
                    motion=N.tolist(), inertia=M.tolist(), projected_damping=D.tolist(),
                    A_undamped=A0.tolist(), A_projected_viscous=A1.tolist(),
                    B=B.tolist(), K_fixed=K.tolist(),
                    reference="nominal unloaded pose; ideal wrench delay; not actual torque delay")
    (args.output / "matrices.json").write_text(json.dumps(matrices, indent=2))
    print("Keeps K fixed. Omits compliant/slipping contacts, allocator and delayed joint bias/Jacobian.")
    print("Sensitivity study only; not a delay-margin proof for MuJoCo or hardware.")


if __name__ == "__main__":
    main()
