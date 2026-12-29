"""Trace three validation cases to see what happens first in each fall. Simulation only.

Run all 9:  python -m experiments.matched_dlqr_failure_study --output results/failure_study
Nearby:     python -m experiments.matched_dlqr_failure_study --nearby results/failure_study/nearby.csv
Watch one:  python -m experiments.matched_dlqr_failure_study --show fresh_right_180N --controller body-pd

The gains come from the archived selection and are not changed. These cases have
already been seen, so the results explain the earlier outcomes. They are not new
validation. The trace callback only reads the simulation.
"""
import argparse
import csv
import json
import math
from dataclasses import replace
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from controllers.dlqr_tuning import candidate_gains
from controllers.qp_diagnostics import ForcePlanError
from controllers.wrench_lqr import WRENCH_SCALE
from experiments.body_pd_pole_study import build_gains
from experiments.body_pd_study import configuration
from experiments.delay_response_study import OBSERVE
from experiments.lqr_v2_gain_study import classify
from experiments.lqr_v3_validation import TraceStats, set_actual_friction
from experiments.matched_dlqr_study import FROZEN_PD, ORIGINAL_LQR, VALIDATION
from experiments.matched_dlqr_viewer import verify_selection
from experiments.push_limit import standing_again, survived
from experiments.research_diagnostics import provenance, write_csv
from models.standing_model import standing_model
from simulation.pd_standing import FEET, ROOT
from simulation.push_test import DT, PUSH, load_model, motor_utilization, push

ARCHIVE = ROOT / "experiments/results/2026-12-29/matched_dlqr_20261229_211812"
CASE_NAMES = ("fresh_backward_310N", "fresh_right_180N", "fresh_rear_low_mu")
CASES = {case.name: case for case in VALIDATION if case.name in CASE_NAMES}
CONTROLLERS = {"v3": ORIGINAL_LQR, "body-pd": FROZEN_PD, "tuned-dlqr": "dlqr_w1.00_v0.5"}
WRENCH = ("fx", "fy", "fz", "mx", "my", "mz")
STATE = ("dx", "dy", "dz", "roll", "pitch", "yaw", "vx", "vy", "vz", "wx", "wy", "wz")

# Event definitions, fixed before any trace was inspected.
HOLD_S = 0.02           # "sustained" means at least this long without a gap
TORQUE_LIMIT = 0.99     # fraction of the motor limit
LIGHT_FOOT_N = 1.0      # normal force
SLIP_MM = 10.0          # horizontal movement of any foot since the push began
RESIDUAL = 1.0          # planned minus desired wrench, in units of 30 N and 5 N m
MIN_SWING_DEG = 0.5     # smaller oscillation peaks are ignored
GROWTH = 1.05           # each peak must exceed the previous one by 5 %
EVENTS = ("growing_oscillation", "foot_below_1N", "partial_contact", "partial_contact_sustained",
          "wrench_not_met", "requested_torque_99pct", "applied_torque_99pct",
          "applied_torque_99pct_sustained", "slip_10mm", "tilt_5deg", "tilt_20deg", "stop")
# Added after the first look at the traces. The base has moved past the pair of feet
# on the side it was pushed towards, so its weight pulls it over.
LATE_EVENTS = ("base_past_support_feet",)
SUPPORT = {"forward": ("FR", "FL"), "backward": ("RR", "RL"),
           "left": ("FL", "RL"), "right": ("FR", "RR")}

# One condition changed at a time around the three cases, with the same gains.
# Chosen after the nine traces, to see how close each outcome is to a change.
NEARBY = {
    "fresh_backward_310N": [dict(force_N=f) for f in (290, 300, 305, 315, 320, 330)],
    "fresh_right_180N": [dict(force_N=f) for f in (160, 170, 175, 185, 190)],
    "fresh_rear_low_mu": [*(dict(delay_ms=d) for d in (0, 10, 18, 22, 24, 28, 30)),
                          *(dict(friction_mu=m) for m in (0.24, 0.32, 0.40)),
                          *(dict(force_N=f) for f in (95, 115)),
                          dict(payload_x_m=0.0), dict(payload_kg=0, payload_x_m=0.0)],
}


def frozen_gains():
    """Return the gains and spectral radii of the three archived controllers."""
    matrices, radii = build_gains()
    nominal = standing_model("wrench", "planted").discretize(DT)
    tuned, tuned_radii, _ = candidate_gains(nominal.A, nominal.B)
    matrices.update(tuned)
    radii.update(tuned_radii)
    if verify_selection(ARCHIVE / "selection.json", matrices) != CONTROLLERS["tuned-dlqr"]:
        raise ValueError("the archive selected another controller")
    return ({k: matrices[k] for k in CONTROLLERS.values()},
            {k: radii[k] for k in CONTROLLERS.values()})


def recording_factory(factory, holder):
    """Build the same controller, and keep the state vector of each command."""
    def make(model, data):
        controller = factory(model, data)
        read_state = controller.state

        def state():
            controller.last_state = read_state()
            return controller.last_state
        controller.state = state
        holder.append(controller)
        return controller
    return make


def extra_columns(controller, sample):
    """Body velocity, controller state and motor use, read after the step."""
    data, start = controller.data, controller.base_velocity_address
    row = {f"body_v{a}_m_s": float(v) for a, v in zip("xyz", data.qvel[start:start + 3])}
    # MuJoCo stores a free joint's angular velocity in body axes.
    row |= {f"body_w{a}_rad_s": float(v) for a, v in zip("xyz", data.qvel[start + 3:start + 6])}
    row |= {f"state_{name}": float(v) for name, v in zip(STATE, controller.last_state)}
    requested = np.array([sample[f"requested_tau_{j}_Nm"] for j in range(12)])
    row["requested_max_torque_fraction"] = float(np.max(
        motor_utilization(requested, controller.lower, controller.upper)))
    residual = np.array([sample[f"planned_{a}"] - sample[f"desired_{a}"] for a in WRENCH])
    row["scaled_wrench_residual"] = float(np.linalg.norm(residual / WRENCH_SCALE))
    return row


def first_time(times, mask, hold=0.0):
    """Start of the first period where `mask` stays true for `hold` seconds."""
    need = max(1, round(hold / DT))
    count = 0
    for i, on in enumerate(mask):
        count = count + 1 if on else 0
        if count == need:
            return float(times[i - need + 1])
    return None


def growing_oscillation(times, angle):
    """Time of the first of three alternating peaks that each grow by 5 %.

    Only peaks after the push count. `angle` is relative to the pose before the push.
    """
    peaks = []
    for i in range(1, len(angle) - 1):
        if (times[i] > PUSH and abs(angle[i]) >= MIN_SWING_DEG
                and (angle[i] - angle[i - 1]) * (angle[i + 1] - angle[i]) <= 0
                and abs(angle[i]) >= max(abs(angle[i - 1]), abs(angle[i + 1]))):
            if peaks and np.sign(angle[peaks[-1]]) == np.sign(angle[i]):
                if abs(angle[i]) > abs(angle[peaks[-1]]):
                    peaks[-1] = i   # same swing, higher point
            else:
                peaks.append(i)
    for a, b, c in zip(peaks, peaks[1:], peaks[2:]):
        if abs(angle[b]) > GROWTH * abs(angle[a]) and abs(angle[c]) > GROWTH * abs(angle[b]):
            return float(times[a])
    return None


def base_margin(samples, direction):
    """Distance in mm from the base to the feet on the pushed side.

    It is positive while the base is on the inner side of those feet.
    """
    axis = "x" if direction in ("forward", "backward") else "y"
    sign = 1 if direction in ("forward", "left") else -1
    return np.array([1000 * sign * (np.mean([s[f"{f}_{axis}_m"] for f in SUPPORT[direction]])
                                    - s[f"base_{axis}_m"]) for s in samples])


def find_events(samples, direction, stopped):
    """First time of each event after the push starts, in seconds, or None."""
    post = [s for s in samples if s["time_s"] > 0]
    t = np.array([s["time_s"] for s in post])

    def column(name):
        return np.array([s[name] for s in post], dtype=float)
    roll, pitch = column("relative_roll_deg"), column("relative_pitch_deg")
    tilt = np.maximum(abs(roll), abs(pitch))
    normal = np.array([column(f"{f}_normal_contact_N") for f in FEET])
    feet = np.array([[column(f"{f}_x_m"), column(f"{f}_y_m")] for f in FEET])
    slip = 1000 * np.linalg.norm(feet - feet[:, :, :1], axis=1).max(axis=0)
    applied = column("applied_max_torque_fraction") >= TORQUE_LIMIT
    partial = column("contacts") < 4
    return {
        "growing_oscillation": growing_oscillation(
            t, roll if direction in ("left", "right") else pitch),
        "foot_below_1N": first_time(t, normal.min(axis=0) < LIGHT_FOOT_N),
        "partial_contact": first_time(t, partial),
        "partial_contact_sustained": first_time(t, partial, HOLD_S),
        "wrench_not_met": first_time(t, column("scaled_wrench_residual") > RESIDUAL),
        "requested_torque_99pct": first_time(
            t, column("requested_max_torque_fraction") >= TORQUE_LIMIT),
        "applied_torque_99pct": first_time(t, applied),
        "applied_torque_99pct_sustained": first_time(t, applied, HOLD_S),
        "slip_10mm": first_time(t, slip > SLIP_MM),
        "tilt_5deg": first_time(t, tilt > 5),
        "tilt_20deg": first_time(t, tilt > 20),
        "stop": float(t[-1]) if stopped else None,
        "base_past_support_feet": first_time(t, base_margin(post, direction) < 0),
    }


def simulate(case, label, matrices, radii, show=False, slow=2.0):
    """Run one case. Returns its summary row and its trace."""
    model = load_model(case.payload_kg, case.payload_x_m)
    set_actual_friction(model, case.friction_mu)
    setup = configuration(label, matrices, radii)
    made, samples, stats = [], [], TraceStats()
    setup["controller_factory"] = recording_factory(setup["controller_factory"], made)

    def collect(sample):
        controller = made[0]
        if not hasattr(controller, "base_velocity_address"):
            trunk = controller.model.body("base_link").id
            controller.base_velocity_address = int(controller.model.body_dofadr[trunk])
        stats.add(sample)
        samples.append(sample | extra_columns(controller, sample))

    row = vars(case).copy() | dict(controller=label, dt_s=DT, push_duration_s=PUSH,
                                   observation_target_s=OBSERVE,
                                   nominal_linear_radius=radii[label])
    try:
        result = push(model, direction=case.direction, force=case.force_N,
                      delay=case.delay_ms / 1000, observe=OBSERVE, trace=collect,
                      show=show, slow=slow, **setup)
        row.update(result, status=classify(result))
    except ForcePlanError as error:
        row.update(status="controller_stop", error=str(error))
    row.update(stats.metrics(case.friction_mu))
    row["protocol_valid"] = row["friction_check"] in ("verified", "vendor_unmodified")
    row["standing_again"], row["survived"] = standing_again(row), survived(row)
    return row, samples


def job(arguments):
    return simulate(*arguments)


def nearby_job(arguments):
    """Run one changed condition. The row says how long the run lasted after the push began."""
    row, samples = simulate(*arguments)
    row["last_time_s"] = samples[-1]["time_s"]
    row["smallest_base_margin_mm"] = float(base_margin(samples, row["direction"]).min())
    return row


def run_nearby(path, matrices, radii):
    if path.exists():
        raise FileExistsError(path)
    jobs = [(replace(CASES[name], **change), label, matrices, radii)
            for name, changes in NEARBY.items() for change in changes
            for label in CONTROLLERS.values()]
    with Pool(min(12, len(jobs))) as pool:
        rows = pool.map(nearby_job, jobs, chunksize=1)
    changes = [change for group in NEARBY.values() for change in group for _ in CONTROLLERS]
    for row, change in zip(rows, changes):
        row["changed"] = ", ".join(f"{k}={v:g}" for k, v in change.items())
    write_csv(path, rows)
    for i in range(0, len(rows), len(CONTROLLERS)):
        print(rows[i]["name"], rows[i]["changed"], "|", ", ".join(
            "stood" if r["standing_again"] else f"{r['status']} at {r['last_time_s']:.2f} s"
            for r in rows[i:i + len(CONTROLLERS)]))


def compare_with_archive(rows):
    """Largest difference from the archived numbers. Raises if an outcome differs."""
    with (ARCHIVE / "validation.csv").open(encoding="utf-8") as file:
        archive = {(r["name"], r["controller"]): r for r in csv.DictReader(file)}
    largest = 0.0
    for row in rows:
        old = archive[row["name"], row["controller"]]
        if old["status"] != row["status"] or old["standing_again"] != str(row["standing_again"]):
            raise RuntimeError(f"{row['name']} {row['controller']}: outcome differs from the archive")
        largest = max(largest, *(abs(float(old[k]) - row[k]) for k in
                                 ("peak_deg", "final_height_error_mm", "observed_time_s")))
    return largest


def relative_paths(info):
    return {k: str(Path(v).relative_to(ROOT)) if k.endswith("_path") else v
            for k, v in info.items()}


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--output", type=Path, help="new folder for the 9 runs")
    parser.add_argument("--nearby", type=Path, help="new CSV for the changed conditions")
    parser.add_argument("--show", choices=CASE_NAMES, help="watch one case, save nothing")
    parser.add_argument("--controller", choices=CONTROLLERS, default="body-pd")
    parser.add_argument("--slow", type=float, default=4.0, help="slow-motion factor for --show")
    args = parser.parse_args()
    if sum(x is not None for x in (args.output, args.nearby, args.show)) != 1:
        parser.error("give one of --output, --nearby and --show")
    if not (math.isfinite(args.slow) and args.slow > 0):
        parser.error("--slow must be positive")
    matrices, radii = frozen_gains()
    if args.nearby:
        run_nearby(args.nearby, matrices, radii)
        return
    if args.show:
        row, _ = simulate(CASES[args.show], CONTROLLERS[args.controller], matrices, radii,
                          show=True, slow=args.slow)
        if row.get("stop_reason") == "viewer_closed":
            print("The window was closed before the run ended, so there is no result.")
        else:
            print(f"{args.show}, {args.controller}: {row['status']}, "
                  f"stood again: {'yes' if row['standing_again'] else 'no'}")
        return
    args.output.mkdir(parents=True, exist_ok=False)
    info = relative_paths(provenance())
    jobs = [(CASES[name], label, matrices, radii)
            for name in CASE_NAMES for label in CONTROLLERS.values()]
    with Pool(len(jobs)) as pool:
        results = pool.map(job, jobs, chunksize=1)
    rows, events = [], []
    for row, samples in results:
        margin = base_margin([s for s in samples if s["time_s"] > 0], row["direction"])
        row["smallest_base_margin_mm"] = float(margin.min())
        rows.append(row)
        for sample, value in zip(samples, base_margin(samples, row["direction"])):
            sample["base_margin_mm"] = float(value)
        write_csv(args.output / f"{row['name']}__{row['controller']}.csv", samples)
        events.append({"name": row["name"], "controller": row["controller"],
                       "status": row["status"],
                       **find_events(samples, row["direction"], not row.get("completed"))})
    write_csv(args.output / "summary.csv", rows)
    write_csv(args.output / "events.csv", events)
    (args.output / "provenance.json").write_text(json.dumps(info, indent=2) + "\n")
    (args.output / "gains.json").write_text(json.dumps(
        {k: v.tolist() for k, v in matrices.items()}, indent=2) + "\n")
    if not all(row["protocol_valid"] for row in rows):
        raise RuntimeError("the friction check failed, do not use these runs")
    print(f"9 outcomes match the archive; largest number difference {compare_with_archive(rows):.2g}")
    for event in events:
        order = sorted((v, k) for k, v in event.items() if k in EVENTS + LATE_EVENTS and v is not None)
        print(f"\n{event['name']} | {event['controller']} | {event['status']}")
        print("  " + ", ".join(f"{k} {v:.3f}" for v, k in order))


if __name__ == "__main__":
    main()
