"""Long-window small-pulse/local-response screen; corrected V3, simulation only."""
import argparse
import json
from pathlib import Path

import numpy as np

from controllers.qp_diagnostics import ForcePlanError
from experiments.lqr_v2_axis_study import options
from experiments.lqr_v2_gain_study import classify
from experiments.lqr_v3_validation import PROFILES, TraceStats
from experiments.push_limit import standing_again, survived
from experiments.research_diagnostics import provenance, trace_summary, write_csv
from simulation.push_test import DT, load_model, push

DELAYS = (0, 10, 12, 16, 24, 32, 34)
PAYLOADS = (0, 5)
OBSERVE = 12.0
PROFILE = next(p for p in PROFILES if p.name == "v3_candidate")
FIELDS = ("time_s", "roll_deg", "pitch_deg", "yaw_deg", "base_z_m",
          "height_error_mm", "base_x_m", "base_y_m", "relative_roll_deg",
          "relative_pitch_deg", "contacts", "nonfoot_world_contacts",
          "applied_max_torque_fraction", "applied_motors_ge_99pct",
          "force_x_N", "force_y_N", "desired_fz", "planned_fz",
          "desired_mx", "planned_mx", "desired_my", "planned_my")


def paired_response(control, pulse, observe=OBSERVE):
    """Compare equal-time post-onset samples, never extrapolate a truncated trace.

    Only complete paired windows produce a late-window RMS. A small response
    in one disturbance direction does not establish full-state stability.
    """
    a = {round(r["time_s"]/DT): r for r in control if r["time_s"] > 0}
    b = {round(r["time_s"]/DT): r for r in pulse if r["time_s"] > 0}
    steps = sorted(a.keys() & b.keys())
    end = round(observe/DT)
    result = dict(shared_samples=len(steps), shared_duration_s=len(steps)*DT,
                  full_paired_window=steps == list(range(1, end+1)))
    if not steps:
        return result
    times = np.asarray(steps)*DT
    tilt = np.asarray([[b[i][k]-a[i][k] for k in ("roll_deg", "pitch_deg")] for i in steps])
    height = np.array([b[i]["height_error_mm"]-a[i]["height_error_mm"] for i in steps])
    result["paired_peak_tilt_deg"] = float(np.max(np.abs(tilt)))
    result["paired_peak_height_mm"] = float(np.max(np.abs(height)))
    early = (times > .1) & (times <= 1.)
    if steps[0] == 1 and np.count_nonzero(early) == round(1./DT)-round(.1/DT):
        result["paired_early_tilt_rms_deg"] = float(np.sqrt(np.mean(np.sum(tilt[early]**2, axis=1))))
    if result["full_paired_window"]:
        late = times > observe-2.
        result["paired_late_tilt_rms_deg"] = float(np.sqrt(np.mean(np.sum(tilt[late]**2, axis=1))))
    return result


def run(payload, delay, force, out):
    name = f"mass_{payload}kg_delay_{delay}ms_force_{force}N"
    folder = out / name
    folder.mkdir()
    row = dict(name=name, payload_kg=payload, delay_ms=delay, force_N=force,
               direction="left", controller="v3_candidate_stance_bounds",
               dt_s=DT, observation_target_s=OBSERVE)
    samples, stats = [], TraceStats()

    def collect(sample):
        stats.add(sample)
        samples.append({k: sample[k] for k in FIELDS if k in sample})

    try:
        model = load_model(payload, 0.)
        result = push(model, direction="left", force=force, delay=delay/1000,
                      observe=OBSERVE, trace=collect,
                      **options(PROFILE, stance_only_bounds=True))
        row.update(result, status=classify(result))
        if "prepush_base_z_m" not in result:
            row.pop("peak_deg", None)
    except ForcePlanError as exc:
        exc.save(folder / "qp_failure.npz", case=name, controller=row["controller"])
        row.update(status="controller_stop", error=str(exc))
    except (RuntimeError, ValueError, FloatingPointError) as exc:
        row.update(status="controller_stop", error=str(exc))
    row.update(stats.metrics(None), **trace_summary(samples))
    row["standing_again"] = standing_again(row)
    row["survived"] = survived(row)
    write_csv(folder / "trace.csv", samples)
    print(f"{name:34s} {row['status']:20s} stood={row['standing_again']} "
          f"observed={row['trace_postpush_duration_s']:.3f}s", flush=True)
    return row, samples


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", required=True, type=Path)
    p.add_argument("--amplitude-screen", action="store_true",
                   help="instead screen 10..60 N at 32 and 34 ms, centered 5 kg")
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / "provenance.json").write_text(json.dumps(provenance(), indent=2))
    rows, pairs = [], []
    if args.amplitude_screen:
        print("SIMULATION ONLY | 12 runs | centered 5 kg | fixed corrected V3 | 12 s observation",
              flush=True)
        for delay in (32, 34):
            for force in (10, 20, 30, 40, 50, 60):
                row, _ = run(5, delay, force, args.output)
                rows.append(row)
        write_csv(args.output / "summary.csv", rows)
        print("One trial per grid point; do not infer monotonicity or a guaranteed threshold.")
        return
    print("SIMULATION ONLY | 30 runs | fixed corrected V3 | 12 s post onset", flush=True)
    for mass in PAYLOADS:
        for delay in DELAYS:
            zero, a = run(mass, delay, 0, args.output)
            tiny, b = run(mass, delay, 2, args.output)
            rows.extend((zero, tiny))
            pairs.append(dict(payload_kg=mass, delay_ms=delay,
                              control_status=zero["status"], pulse_status=tiny["status"],
                              **paired_response(a, b)))
            # Repeat the known loaded 60 N boundary with a longer observation window.
            if mass == 5 and delay in (32, 34):
                large, _ = run(mass, delay, 60, args.output)
                rows.append(large)
    write_csv(args.output / "summary.csv", rows)
    write_csv(args.output / "tiny_pulse_pairs.csv", pairs)
    print("One deterministic trial per condition, lateral excitation only; no stability proof.")


if __name__ == "__main__":
    main()
