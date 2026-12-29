"""Independent body-wrench PD design and fixed validation; simulation only."""
import argparse
import json
import math
from pathlib import Path

import numpy as np

from controllers.body_pd_poles import axis_pd_gain, development_score
from controllers.qp_diagnostics import ForcePlanError
from experiments.body_pd_study import configuration, gains as reference_gains
from experiments.delay_response_study import OBSERVE
from experiments.lqr_v2_gain_study import classify
from experiments.lqr_v3_validation import (TraceStats, ValidationCase,
                                          set_actual_friction)
from experiments.push_limit import standing_again, survived
from experiments.relative_velocity_study import CASES
from experiments.research_diagnostics import provenance, write_csv
from models.standing_model import standing_model
from simulation.push_test import DT, PUSH, load_model, push

# Nominal target frequencies (rad/s) and a simple, fixed search grid.
# No Riccati gain enters these candidates.
BASE_OMEGA = np.array([10., 10., 18., 28., 14., 14.])
PROFILES = tuple((f"pole_pd_s{scale:.1f}_z{zeta:.1f}", scale, zeta)
                 for scale in (.7, 1., 1.3) for zeta in (.8, 1.1))
DEV_NAMES = ("nominal_10ms", "center_static_34ms", "center_58N_34ms",
             "rear_5kg", "left_180N", "forward_220N", "backward_300N")
DEV = tuple(next(c for c in CASES if c.name == n) for n in DEV_NAMES)
# Declared before running candidates. No validation outcomes used in selection.
VALIDATION = (
    ValidationCase("load_4kg_static", "payload", "left", 0, 26, 4),
    ValidationCase("load_6kg_28ms", "payload_delay", "left", 65, 28, 6),
    ValidationCase("load_5kg_right_32ms", "payload_delay", "right", 55, 32, 5),
    ValidationCase("load_8kg_front", "offset_payload", "forward", 75, 18, 8, .12),
    ValidationCase("load_6kg_rear", "offset_payload", "backward", 80, 20, 6, -.12),
    ValidationCase("left_190N", "strong_push", "left", 190, 12),
    ValidationCase("right_170N", "strong_push", "right", 170, 16),
    ValidationCase("forward_230N", "strong_push", "forward", 230, 16),
    ValidationCase("backward_320N", "strong_push", "backward", 320, 16),
    ValidationCase("low_mu_035", "friction", "right", 100, 18, 4, 0., .35),
    ValidationCase("high_mu_065", "friction", "forward", 145, 20, 3, 0., .65),
    ValidationCase("combined_rear_low_mu", "combined", "backward", 110, 24, 6, -.12, .30),
)
REFERENCE = ("joint_pd_tuned", "body_pd_diagonal", "v3_lqr")


def build_gains():
    nominal = standing_model("wrench", "planted")
    digital = nominal.discretize(DT)
    matrices, radii = reference_gains()
    for label, scale, zeta in PROFILES:
        K = axis_pd_gain(nominal.A, nominal.B, DT, BASE_OMEGA * scale, zeta)
        matrices[label] = K
        radii[label] = float(np.max(np.abs(np.linalg.eigvals(digital.A - digital.B @ K))))
    return matrices, radii


def run(case, label, matrices, radii, out, stage):
    row = vars(case).copy() | dict(stage=stage, controller=label, dt_s=DT,
        push_duration_s=PUSH, observation_target_s=OBSERVE,
        nominal_linear_radius=radii.get(label))
    stats = TraceStats()
    folder = out / f"{case.name}__{label}"
    folder.mkdir()
    try:
        model = load_model(case.payload_kg, case.payload_x_m)
        set_actual_friction(model, case.friction_mu)
    except (RuntimeError, ValueError, FloatingPointError) as error:
        row.update(status="setup_error", protocol_valid=False, standing_again=False,
                   survived=False, error=str(error))
        return row
    try:
        result = push(model, direction=case.direction, force=case.force_N,
                      delay=case.delay_ms / 1000, observe=OBSERVE, trace=stats.add,
                      **configuration(label, matrices, radii))
        row.update(result, status=classify(result))
        row.pop("lqr_radius", None)
        if "prepush_base_z_m" not in result:
            row.pop("peak_deg", None)
    except ForcePlanError as error:
        error.save(folder / "qp_failure.npz", case=case.name, controller=label)
        row.update(status="controller_stop", error=str(error))
    except (RuntimeError, ValueError, FloatingPointError) as error:
        row.update(status="controller_stop", error=str(error))
    row.update(stats.metrics(case.friction_mu))
    row["simulation_status"] = row["status"]
    row["protocol_valid"] = row["friction_check"] in ("verified", "vendor_unmodified")
    if not row["protocol_valid"]:
        row["status"] = "friction_unverified"
    row["standing_again"] = standing_again(row)
    row["survived"] = survived(row)
    if (row["protocol_valid"] and row.get("completed")
            and math.isclose(row.get("observed_time_s", 0.), OBSERVE)):
        row["rms_torque_Nm"] = math.sqrt(row["effort"] / (12 * OBSERVE))
    print(f"{stage} {case.name:24} {label:20} {row['status']:19} "
          f"stood={row['standing_again']} peak={row.get('peak_deg', float('nan')):.3f}",
          flush=True)
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", required=True, type=Path)
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / "provenance.json").write_text(json.dumps(provenance(), indent=2))
    matrices, radii = build_gains()
    (args.output / "gains.json").write_text(json.dumps(dict(
        matrices={k: v.tolist() for k, v in matrices.items()},
        nominal_linear_radius=radii, base_omega_rad_s=BASE_OMEGA.tolist(),
        profiles=PROFILES, development_cases=[vars(c) for c in DEV],
        validation_cases=[vars(c) for c in VALIDATION]), indent=2))
    (args.output / "development").mkdir()
    labels = tuple(x[0] for x in PROFILES)
    rows = [run(c, k, matrices, radii, args.output / "development", "dev")
            for c in DEV for k in labels]
    write_csv(args.output / "development.csv", rows)
    if not all(r["protocol_valid"] for r in rows):
        raise RuntimeError("invalid development protocol: no candidate selected")
    scores = {k: development_score([r for r in rows if r["controller"] == k])
              for k in labels}
    winner = min(labels, key=scores.get)
    print("\nDevelopment scores (negative standing count, negative survival count, capped mean peak):")
    for k, score in scores.items():
        print(k, score, flush=True)
    print("Frozen independent PD:", winner, flush=True)
    (args.output / "selection.json").write_text(json.dumps(dict(
        selected=winner, scores=scores, selection_rule="lexicographic score, then declared profile order",
        selected_gain=matrices[winner].tolist()), indent=2))
    # No retune after this point. The reference gains and the selected PD
    # stay exactly the same throughout validation.
    (args.output / "validation").mkdir()
    variants = (*REFERENCE, winner)
    validation = [run(c, k, matrices, radii, args.output / "validation", "val")
                  for c in VALIDATION for k in variants]
    write_csv(args.output / "validation.csv", validation)
    print("\nVALIDATION | valid / stood / survived:")
    for k in variants:
        rr = [r for r in validation if r["controller"] == k]
        print(k, f"{sum(r['protocol_valid'] for r in rr)}/{len(rr)}",
              f"{sum(r['standing_again'] for r in rr)}/{len(rr)}",
              f"{sum(r['survived'] for r in rr)}/{len(rr)}")
    print("One simulation trial per condition; not hardware approval.")


if __name__ == "__main__":
    main()
