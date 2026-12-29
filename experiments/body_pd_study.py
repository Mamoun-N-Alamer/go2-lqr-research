"""Simulation-only, matched joint-PD / diagonal body-PD / V3 LQR ablation."""
import argparse
import json
import math
from pathlib import Path

import numpy as np

from controllers.body_pd import diagonal_body_gain
from controllers.qp_diagnostics import ForcePlanError
from controllers.wrench_lqr import discrete_lqr
from experiments.delay_response_study import OBSERVE, PROFILE
from experiments.lqr_v2_axis_study import axis_scales, options
from experiments.lqr_v2_gain_study import classify
from experiments.lqr_v3_validation import TraceStats
from experiments.push_limit import standing_again, survived
from experiments.relative_velocity_study import CASES, TRACE_FIELDS
from experiments.research_diagnostics import provenance, write_csv
from models.standing_model import standing_model
from simulation.push_test import DT, PUSH, load_model, push


VARIANTS = ("joint_pd_original", "joint_pd_tuned", "body_pd_diagonal", "v3_lqr")


def gains():
    """Compute fixed gains on the unloaded nominal model, never the test plant."""
    model = standing_model("wrench", "planted").discretize(DT)
    q, r = axis_scales(PROFILE.force_scales)
    full = discrete_lqr(model.A, model.B, q, r)
    diagonal = diagonal_body_gain(full)
    matrices = {"body_pd_diagonal": diagonal, "v3_lqr": full}
    radii = {key: float(np.max(np.abs(np.linalg.eigvals(model.A - model.B @ K))))
             for key, K in matrices.items()}
    return matrices, radii


def configuration(variant, matrices, radii):
    if variant == "joint_pd_original":
        return dict(gravity=True, kp=80., kd=2.)
    if variant == "joint_pd_tuned":
        return dict(gravity=True, kp=60., kd=2.)
    if variant not in matrices:
        raise ValueError(f"unknown variant {variant}")
    base_factory = options(PROFILE, stance_only_bounds=True)["controller_factory"]

    def factory(model, data):
        ctrl = base_factory(model, data)
        # Both controllers literally use the same state and command methods.
        # Only the gain differs in the diagonal ablation.
        ctrl.K = matrices[variant].copy()
        ctrl.radius = radii[variant]
        return ctrl

    return dict(gravity=False, controller_factory=factory)


def run(case, variant, matrices, radii, out, traces=False, viewer=False, slow=2.):
    row = vars(case).copy() | dict(controller=variant, dt_s=DT, push_duration_s=PUSH,
        observation_target_s=OBSERVE, nominal_linear_radius=radii.get(variant),
        stance_only_bounds=(True if variant in matrices else None))
    folder = out / f"{case.name}__{variant}"
    folder.mkdir()
    stats, samples = TraceStats(), []

    def collect(sample):
        stats.add(sample)
        if traces:
            samples.append({k: sample[k] for k in TRACE_FIELDS if k in sample})

    try:
        model = load_model(case.payload_kg, case.payload_x_m)
        result = push(model, direction=case.direction, force=case.force_N,
                      delay=case.delay_ms / 1000, observe=OBSERVE,
                      trace=collect, show=viewer, slow=slow,
                      **configuration(variant, matrices, radii))
        row.update(result, status=classify(result))
        # The legacy name "lqr_radius" is misleading for the body-PD ablation.
        row.pop("lqr_radius", None)
        if "prepush_base_z_m" not in result:
            row.pop("peak_deg", None)
    except ForcePlanError as error:
        error.save(folder / "qp_failure.npz", case=case.name, controller=variant)
        row.update(status="controller_stop", error=str(error))
    except (RuntimeError, ValueError, FloatingPointError) as error:
        row.update(status="controller_stop", error=str(error))
    row.update(stats.metrics(None))
    row["standing_again"] = standing_again(row)
    row["survived"] = survived(row)
    # A fall-shortened effort integral is not comparable to a complete run.
    if row.get("completed") and math.isclose(row.get("observed_time_s", 0.), OBSERVE):
        row["rms_torque_Nm"] = math.sqrt(row["effort"] / (12 * OBSERVE))
    if traces:
        write_csv(folder / "trace.csv", samples)
    print(f"{case.name:25} {variant:19} {row['status']:19} "
          f"stood={row['standing_again']} peak={row.get('peak_deg', float('nan')):.3f}",
          flush=True)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--case", choices=[c.name for c in CASES])
    parser.add_argument("--controller", choices=VARIANTS)
    parser.add_argument("--traces", action="store_true")
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--slow", type=float, default=2.)
    args = parser.parse_args()
    if args.viewer and (args.case is None or args.controller is None):
        parser.error("viewer requires one case and one controller")
    if not math.isfinite(args.slow) or args.slow <= 0:
        parser.error("slow must be positive and finite")
    cases = [c for c in CASES if args.case in (None, c.name)]
    variants = [v for v in VARIANTS if args.controller in (None, v)]
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / "provenance.json").write_text(json.dumps(provenance(), indent=2))
    matrices, radii = gains()
    (args.output / "gains.json").write_text(json.dumps(dict(
        matrices={k: v.tolist() for k, v in matrices.items()},
        nominal_linear_radius=radii, force_scales=list(PROFILE.force_scales),
        state_order=["dx", "dy", "dz", "roll", "pitch", "yaw",
                     "vx", "vy", "vz", "wx", "wy", "wz"],
        input_order=["Fx", "Fy", "Fz", "Mx", "My", "Mz"]), indent=2))
    print("SIMULATION ONLY | diagonal gains inherited, not independently tuned")
    print(f"{len(cases)} cases x {len(variants)} variants")
    for variant, radius in radii.items():
        print(f"{variant}: nominal ideal linear radius {radius:.6f}")
    rows = []
    for case in cases:
        for variant in variants:
            rows.append(run(case, variant, matrices, radii, args.output,
                            args.traces, args.viewer, args.slow))
    write_csv(args.output / "summary.csv", rows)
    print("\nStood / survived:")
    for variant in variants:
        selected = [r for r in rows if r["controller"] == variant]
        print(f"{variant:19} {sum(r['standing_again'] for r in selected)}/{len(selected)} "
              f"{sum(r['survived'] for r in selected)}/{len(selected)}")
    print("Development screen only; one trial per condition; no hardware approval.")


if __name__ == "__main__":
    main()
