"""Reproducible linear-model DLQI and Kalman-filter experiments. No MuJoCo required."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import numpy as np

from controllers.dlqi import E, baseline_gain, design
from controllers.standing_kalman import (MEAS_STD, StandingKalman, observability_rank,
                                         output_matrix)

REFERENCE = Path(__file__).resolve().parent / "research_reference/standing_model_data.json"
STATE = ("dx", "dy", "dz", "roll", "pitch", "yaw", "vx", "vy", "vz", "wx", "wy", "wz")


def nominal():
    raw = REFERENCE.read_bytes()
    j = json.loads(raw)
    return (np.array(j["Ad_planted_wrench"]), np.array(j["Bd_planted_wrench"]),
            output_matrix(np.array(j["joint_map"])), float(j["sample_time"]),
            hashlib.sha256(raw).hexdigest())


def trial(A, B, C, dt, gain, lqi, variant, seed=42, duration=12.0):
    """Known control input; constant load and push NOT supplied to estimator."""
    rng = np.random.default_rng(seed)
    x, xi = np.zeros(12), np.zeros(3)
    kf = StandingKalman(A, B, C)
    u = np.zeros(6)
    rows, errors, raw_errors = [], [], []
    for i in range(round(duration/dt)+1):
        t = i*dt
        y = C @ x + rng.normal(0, MEAS_STD[:C.shape[0]])
        if i:
            kf.predict(u)
        est = kf.correct(y)
        feedback = est if variant == "dlqi_estimated" else x
        if variant == "lqr":
            u = -gain @ feedback
        else:
            u = -lqi.Kx @ feedback - lqi.Ki @ xi
            xi += dt * E @ feedback
        # Nominal fixed-model wrench disturbance from 5 kg rear payload.
        # Moment: r_x=-0.10m, force F_z=-49.05N, M_y=-r_x*F_z=-4.905Nm.
        d = np.array([0., 60. if 2 <= t < 2.1 else 0., -49.05, 0., -4.905, 0.])
        rows.append([t, *x, *est, *u, *xi, *y[:6]])
        errors.append(est-x)
        raw_errors.append(y[:6]-np.r_[x[3:6], x[9:12]])
        x = A @ x + B @ (u+d)
    a = np.asarray(rows)
    late = a[:, 0] >= duration-2
    err = np.array(errors)[late]
    rmse = np.sqrt(np.mean(err**2, axis=0))
    raw_rmse = np.sqrt(np.mean(np.array(raw_errors)[late]**2, axis=0))
    return a, {"late_height_mm": float(1000*np.mean(a[late, 3])),
               "late_pitch_deg": float(np.degrees(np.mean(a[late, 5]))),
               "late_height_estimation_rmse_mm": float(1000*rmse[2]),
               "late_roll_estimation_rmse_deg": float(np.degrees(rmse[3])),
               "late_pitch_estimation_rmse_deg": float(np.degrees(rmse[4])),
               "late_raw_pitch_rmse_deg": float(np.degrees(raw_rmse[1])),
               "late_state_rmse": dict(zip(STATE, rmse.tolist()))}


def run(folder):
    A, B, C, dt, sha = nominal()
    lqi, gain = design(A, B, dt), baseline_gain(A, B)
    folder.mkdir(parents=True, exist_ok=False)
    report = {"model_sha256": sha, "dt_s": dt, "seed": 42,
              "observability_full": observability_rank(A, C),
              "observability_imu_only": observability_rank(A, C[:6]),
              "lqi_radius": lqi.radius, "lqr_radius": float(max(abs(np.linalg.eigvals(A-B@gain)))),
              "K_lqr": gain.tolist(), "Kx": lqi.Kx.tolist(), "Ki": lqi.Ki.tolist(), "runs": {}}
    header = ["time_s", *["true_"+n for n in STATE], *["estimate_"+n for n in STATE],
              *["u_"+n for n in ("fx","fy","fz","mx","my","mz")],
              "xi_z","xi_roll","xi_pitch", *["measured_"+n for n in ("roll","pitch","yaw","wx","wy","wz")]]
    for variant in ("lqr", "dlqi", "dlqi_estimated"):
        rows, summary = trial(A, B, C, dt, gain, lqi, variant)
        with (folder / (variant+".csv")).open("x", newline="") as f:
            w = csv.writer(f); w.writerow(header); w.writerows(rows)
        report["runs"][variant] = summary
        print(variant, {k: round(v, 4) for k, v in summary.items() if isinstance(v, float)})
    (folder/"summary.json").write_text(json.dumps(report, indent=2)+"\n")
    print("Ranks (IMU / full):", report["observability_imu_only"], report["observability_full"])
    print("Radii (LQR / DLQI):", report["lqr_radius"], report["lqi_radius"])


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True)
    run(p.parse_args().output)
