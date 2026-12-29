"""Reproducible nominal delayed-wrench analysis; not the delayed-torque simulator."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from controllers.wrench_lqr import STATE_SCALE, WRENCH_SCALE, discrete_lqr

DATA = Path(__file__).resolve().parents[1] / "experiments/research_reference/standing_model_data.json"
SCALES = {"original": (1., 1., 1.), "all_force_x4": (4., 4., 4.), "vertical_x4": (1., 1., 4.)}


def delayed_radius(A, B, K, steps):
    """Augmented model with integer input delay, storing past wrench commands."""
    if steps < 0:
        raise ValueError("delay must be nonnegative")
    n, m = B.shape
    if steps == 0:
        F = A - B @ K
    else:
        F = np.zeros((n+m*steps, n+m*steps))
        F[:n, :n], F[:n, -m:] = A, B
        F[n:n+m, :n] = -K
        F[n+m:, n:-m] = np.eye(m*(steps-1))
    return float(np.max(np.abs(np.linalg.eigvals(F))))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", required=True, type=Path)
    args = parser.parse_args()
    data = json.loads(DATA.read_text())
    A, B = np.array(data["Ad_planted_wrench"]), np.array(data["Bd_planted_wrench"])
    dt = data["sample_time"]
    rows = []
    for name, factors in SCALES.items():
        r = WRENCH_SCALE.copy()
        r[:3] *= factors
        K = discrete_lqr(A, B, STATE_SCALE, r)
        for steps in range(round(.042/dt)+1):
            rho = delayed_radius(A, B, K, steps)
            rows.append(dict(profile=name, delay_ms=steps*dt*1000, radius=rho, stable=rho < 1))
        first = next(row for row in rows if row["profile"] == name and not row["stable"])
        print(f"{name:18s} first unstable grid point {first['delay_ms']:g} ms, rho={first['radius']:.6f}")
    args.csv.parent.mkdir(parents=True, exist_ok=True)
    with args.csv.open("x", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print("Ideal delayed wrench; no joint damping, compliance, torque allocation or contact switching.")
    print("This is not a proof of the simulation/hardware delay margin.")


if __name__ == "__main__":
    main()
