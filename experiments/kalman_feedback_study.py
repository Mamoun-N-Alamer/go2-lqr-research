"""Staged zero-delay estimated-body-feedback screen, MuJoCo simulation only.

First run the nominal exact/estimated pairs, then review the screening gate.
Payload cases are a separate exploratory stage. No hardware, DDS or tuning.
"""
import argparse
import json
import math
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from controllers.dlqi import design
from controllers.standing_kalman import INITIAL_STD, MEAS_STD, PROCESS_STD
from experiments.lqi_kalman_linear import STATE

OBSERVE, SEED = 12., 42
MODES = ("dlqi_exact", "dlqi_estimated")
WRENCH = ("fx", "fy", "fz", "mx", "my", "mz")
# Engineering screen, declared in advance; not hardware acceptance limits.
GATE = dict(height_mm=10., tilt_deg=2., height_rmse_mm=10.,
            attitude_rmse_deg=1., contact_fraction=.95)


@dataclass(frozen=True)
class Case:
    name: str
    stage: str
    direction: str = "left"
    force_N: float = 0.
    payload_kg: float = 0.
    payload_x_m: float = 0.
    noise_scale: float = 1.


CASES = (
    Case("unloaded_clean", "nominal", noise_scale=0.),
    Case("unloaded_static", "nominal"),
    Case("unloaded_left_30N", "nominal", force_N=30.),
    Case("unloaded_forward_30N", "nominal", direction="forward", force_N=30.),
    Case("center_2kg_static", "payload", payload_kg=2.),
    Case("center_5kg_static", "payload", payload_kg=5.),
    Case("rear_5kg_static", "payload", payload_kg=5., payload_x_m=-.10),
    Case("center_5kg_left_30N", "payload", force_N=30., payload_kg=5.),
)


def mean_rmse(samples):
    """RMSE on matched pre-step state/estimate samples; no future truth enters control."""
    if not samples:
        return {}
    err = np.array([s["estimate"] - s["truth"] for s in samples])
    raw = np.array([s["measurement"][:3] - s["truth"][3:6] for s in samples])
    rms = np.sqrt(np.mean(err**2, axis=0))
    raw_rms = np.sqrt(np.mean(raw**2, axis=0))
    return dict(z_rmse_mm=float(1000*rms[2]),
                roll_rmse_deg=float(np.degrees(rms[3])),
                pitch_rmse_deg=float(np.degrees(rms[4])),
                raw_roll_rmse_deg=float(np.degrees(raw_rms[0])),
                raw_pitch_rmse_deg=float(np.degrees(raw_rms[1])))


def observer_metrics(samples, settle_s):
    post = [s for s in samples if s["time_s"] >= settle_s - 1e-9]
    planted = [s for s in post if s["contacts"] == 4]
    return dict(observer_samples=len(samples), observer_post_samples=len(post),
                observer_post_four_contact_samples=len(planted),
                observer_post_four_contact_fraction=len(planted)/len(post) if post else None,
                **{"observer_post_"+k: v for k, v in mean_rmse(post).items()},
                **{"observer_post4_"+k: v for k, v in mean_rmse(planted).items()})


def nominal_gate(rows):
    """Only declare the gate when every nominal case has both arms exactly once."""
    expected = {(c.name, mode) for c in CASES if c.stage == "nominal" for mode in MODES}
    selected = [r for r in rows if r.get("stage") == "nominal"]
    keys = [(r["name"], r["controller"]) for r in selected]
    if set(keys) != expected or len(keys) != len(expected):
        return dict(evaluated=False, passed=None, failures=["nominal matrix incomplete"])
    failures = []
    for row in selected:
        name = row["name"] + "/" + row["controller"]
        if not row.get("standing_again") or not row.get("completed"):
            failures.append(name + ": standing/completion")
            continue
        if row["controller"] != "dlqi_estimated":
            continue
        dt = row.get("dt_s")
        if (dt is None or not math.isfinite(dt) or dt <= 0. or
                row.get("observer_post_samples") != round(OBSERVE / dt)):
            failures.append(name + ": incomplete observer time window")
        bounds = {
            "late_abs_height_mm": GATE["height_mm"],
            "late_abs_roll_deg": GATE["tilt_deg"],
            "late_abs_pitch_deg": GATE["tilt_deg"],
            "observer_post_z_rmse_mm": GATE["height_rmse_mm"],
            "observer_post_roll_rmse_deg": GATE["attitude_rmse_deg"],
            "observer_post_pitch_rmse_deg": GATE["attitude_rmse_deg"],
        }
        for key, limit in bounds.items():
            v = row.get(key)
            if v is None or not math.isfinite(v) or v > limit:
                failures.append(f"{name}: {key} above {limit:g} or missing")
        fraction = row.get("observer_post_four_contact_fraction")
        if fraction is None or not math.isfinite(fraction) or fraction < GATE["contact_fraction"]:
            failures.append(name + ": insufficient four-contact samples")
    return dict(evaluated=True, passed=not failures, failures=failures)


def observer_row(s):
    row = dict(sim_time_s=s["time_s"], contacts=s["contacts"],
               command_clipped=s["command_clipped"])
    for key, label in (("truth", "true"), ("estimate", "estimate"), ("feedback", "feedback")):
        row.update({label+"_"+k: float(v) for k, v in zip(STATE, s[key])})
    row.update({f"measured_{k}": float(v) for k, v in
                zip(("roll", "pitch", "yaw", "wx", "wy", "wz"), s["measurement"][:6])})
    row.update({f"measured_q{i}": float(v) for i,v in enumerate(s["measurement"][6:18])})
    row.update({f"measured_dq{i}": float(v) for i,v in enumerate(s["measurement"][18:])})
    row.update({f"previous_u_{k}": None if s["prediction_u"] is None else float(s["prediction_u"][i])
                for i,k in enumerate(WRENCH)})
    row.update({f"allocated_{k}": float(v) for k,v in zip(WRENCH, s["allocated_wrench"])})
    for label in ("xi_before", "xi_after"):
        row.update({f"{label}_{k}": float(v) for k,v in zip(("z","roll","pitch"),s[label])})
    return row


def run_one(case, mode, sys, folder=None, show=False, slow=2.):
    from controllers.qp_diagnostics import ForcePlanError
    from experiments.lqi_kalman_study import flat_floor
    from experiments.lqr_v2_gain_study import classify
    from experiments.lqr_v3_validation import TraceStats
    from experiments.push_limit import survived, standing_again
    from experiments.research_diagnostics import write_csv
    from simulation.kalman_feedback import build_feedback
    from simulation.push_test import DT, SETTLE, load_model, push

    A, B, C, dt, _ = sys
    d = design(A, B, dt)
    row = asdict(case) | dict(controller=mode, delay_ms=0, dt_s=dt,
                            seed=SEED, feedback_source="kalman" if mode == MODES[1] else "exact",
                            completed=False)
    stats, trace, holder = TraceStats(), [], []

    def factory(model, data):
        loop = build_feedback(model, data, A, B, C, dt, d, estimated=mode == MODES[1],
                              noise_scale=case.noise_scale, seed=SEED)
        holder.append(loop)
        return loop

    def collect(sample):
        stats.add(sample)
        trace.append({k: sample[k] for k in (
            "time_s", "roll_deg", "pitch_deg", "yaw_deg", "height_error_mm",
            "relative_roll_deg", "relative_pitch_deg", "contacts",
            "base_x_m", "base_y_m", "applied_max_torque_fraction",
            "applied_motors_ge_99pct", "applied_torque_squared_Nm2",
            "desired_fx", "desired_fy", "desired_fz", "desired_mx", "desired_my", "desired_mz",
            "planned_fx", "planned_fy", "planned_fz", "planned_mx", "planned_my", "planned_mz",
            "FR_x_m", "FR_y_m", "FL_x_m", "FL_y_m", "RR_x_m", "RR_y_m", "RL_x_m", "RL_y_m"
        )})

    try:
        if not np.isclose(dt, DT):
            raise ValueError("unexpected model sample period")
        model = load_model(case.payload_kg, case.payload_x_m)
        row["obstacles_disabled"] = flat_floor(model)
    except (RuntimeError, ValueError, FloatingPointError) as error:
        row.update(status="setup_error", error=str(error))
    else:
        try:
            result = push(model, gravity=False, direction=case.direction, force=case.force_N,
                          delay=0., observe=OBSERVE, show=show, slow=slow,
                          trace=collect, controller_factory=factory)
            row.update(result, status=classify(result))
        except ForcePlanError as error:
            row.update(status="controller_stop", error=str(error))
            if folder is not None:
                error.save(folder/"qp_failure.npz", case=case.name, controller=mode)
        except (RuntimeError, ValueError, FloatingPointError, KeyError) as error:
            row.update(status="controller_stop", error=str(error))
    row.update(stats.metrics(None))
    row["survived"], row["standing_again"] = survived(row), standing_again(row)
    post = [s for s in trace if s["time_s"] > 0.]
    row["peak_absolute_tilt_deg"] = max((max(abs(s["roll_deg"]), abs(s["pitch_deg"]))
                                         for s in post), default=None)
    if row["completed"]:
        late = [s for s in post if s["time_s"] >= OBSERVE - 2.]
        for field, name in (("height_error_mm", "height_mm"),
                            ("roll_deg", "roll_deg"), ("pitch_deg", "pitch_deg")):
            row["late_abs_"+name] = float(np.mean([abs(s[field]) for s in late]))
    else:
        # A stopped run has an endpoint, not a steady-state error.
        for field in ("final_height_error_mm", "final_roll_deg", "final_pitch_deg"):
            if field in row:
                row["endpoint_"+field.removeprefix("final_")] = row.pop(field)
    if holder:
        samples = holder[0].samples
        row.update(observer_metrics(samples, SETTLE))
        row.update(holder[0].diagnostics())
        if folder is not None:
            write_csv(folder/"observer.csv", [observer_row(s) for s in samples])
    if folder is not None:
        write_csv(folder/"response.csv", trace)
        write_csv(folder/"metrics.csv", [row])  # preserve each run even if later interrupted
    print(f"{case.name:25} {mode:16} {row['status']:20} "
          f"stood={row['standing_again']} height_mm={row.get('late_abs_height_mm')} "
          f"estimate_z_rmse_mm={row.get('observer_post_z_rmse_mm')}", flush=True)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    action = parser.add_mutually_exclusive_group(required=True)
    action.add_argument("--output", type=Path)
    action.add_argument("--show", choices=MODES)
    selection = parser.add_mutually_exclusive_group()
    selection.add_argument("--stage", choices=("nominal", "payload", "all"))
    selection.add_argument("--case", choices=[c.name for c in CASES])
    parser.add_argument("--slow", type=float, default=2.)
    args = parser.parse_args()
    if args.show and not args.case:
        parser.error("--show requires --case")
    if not math.isfinite(args.slow) or args.slow <= 0.:
        parser.error("--slow must be positive and finite")
    cases = [c for c in CASES if (c.name == args.case if args.case else
                                (args.stage == "all" or c.stage == (args.stage or "nominal")))]
    from experiments.lqi_kalman_study import verify_model
    from experiments.research_diagnostics import provenance, write_csv
    sys = verify_model()
    print("SIMULATION ONLY | exact-state vs estimated-body DLQI | zero delay", flush=True)
    if args.show:
        run_one(cases[0], args.show, sys, show=True, slow=args.slow)
        return
    args.output.mkdir(parents=True, exist_ok=False)
    A, B, C, dt, digest = sys
    d = design(A, B, dt)
    (args.output/"provenance.json").write_text(json.dumps(provenance() | {
        "model_sha256": digest, "dt_s": dt, "seed": SEED, "modes": MODES,
        "cases": [asdict(c) for c in cases], "delay_ms": 0, "observation_s": OBSERVE,
        "nominal_heading": 0, "scene": "flat floor, vendor friction unchanged",
        "measurement_std": MEAS_STD.tolist(), "process_std": PROCESS_STD.tolist(),
        "initial_std": INITIAL_STD.tolist(), "Kx": d.Kx.tolist(), "Ki": d.Ki.tolist(),
        "input_proxy": "previous allocated wrench minus nominal support",
        "allocation": "existing simulator geometry, contacts, stance-only bounds and swing control",
        "nominal_gate": GATE, "scope": "development screen, one deterministic seed per case"
    }, indent=2)+"\n")
    print(f"{len(cases)} conditions x {len(MODES)} modes = {len(cases)*len(MODES)} runs", flush=True)
    rows = []
    for case in cases:
        for mode in MODES:
            folder = args.output/f"{case.name}__{mode}"
            folder.mkdir()
            rows.append(run_one(case, mode, sys, folder))
    write_csv(args.output/"summary.csv", rows)
    gate = nominal_gate(rows)
    (args.output/"nominal_gate.json").write_text(json.dumps(gate, indent=2)+"\n")
    for mode in MODES:
        chosen = [r for r in rows if r["controller"] == mode]
        print(mode, "stood", sum(r["standing_again"] for r in chosen), "/",len(chosen),
              "survived",sum(r["survived"] for r in chosen))
    print("Nominal screen:", gate)
    print("Simulation only; no calibrated sensors, delay compensation or hardware approval.")


if __name__ == "__main__":
    main()
