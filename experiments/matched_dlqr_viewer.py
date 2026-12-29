"""Watch historical cases with the exact matched-study controller architecture.

This is deliberately separate from the headless 78-run study: mouse forces,
early viewer closure and viewing outcomes must not alter the experiment.
No new validation cases are exposed before the candidate is frozen.
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np

from controllers.dlqr_tuning import PROFILES, candidate_gains
from controllers.qp_diagnostics import ForcePlanError
from experiments.body_pd_pole_study import VALIDATION as EARLIER_VALIDATION, build_gains
from experiments.body_pd_study import configuration
from experiments.delay_response_study import OBSERVE
from experiments.lqr_v2_gain_study import classify
from experiments.lqr_v3_validation import TraceStats, set_actual_friction
from experiments.matched_dlqr_study import FROZEN_PD, ORIGINAL_LQR
from experiments.push_limit import standing_again, survived
from experiments.relative_velocity_study import CASES as EARLIER_CASES
from models.standing_model import standing_model
from simulation.push_test import DT, PUSH, SETTLE, load_model, push

CASES = {c.name: c for c in (*EARLIER_CASES, *EARLIER_VALIDATION)}
ALIASES = dict(v3=ORIGINAL_LQR, **{"body-pd": FROZEN_PD, "joint-pd": "joint_pd_tuned"})
CANDIDATES = tuple(p.name for p in PROFILES)


def verify_selection(path, matrices):
    """Use the gain file from a completed candidate selection, not a guess."""
    record = json.loads(path.read_text(encoding="utf-8"))
    label = record.get("selected")
    if label not in CANDIDATES:
        raise ValueError("selection does not name a matched DLQR candidate")
    for field, name in (("selected_gain", label), ("frozen_pd_gain", FROZEN_PD),
                        ("original_lqr_gain", ORIGINAL_LQR)):
        recorded = np.asarray(record[field], dtype=float)
        if (recorded.shape != (6, 12) or not np.isfinite(recorded).all()
                or not np.allclose(recorded, matrices[name], rtol=1e-8, atol=1e-7)):
            raise ValueError(f"{field} does not match the nominal gains on this checkout")
    # Render the exact saved selected gain; differences within the check
    # tolerance are only numerical variations in gain reproduction.
    matrices[label] = np.asarray(record["selected_gain"], dtype=float)
    return label


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--case", choices=tuple(CASES), default="nominal_10ms")
    parser.add_argument("--controllers", nargs="+", default=["v3", "body-pd"],
                        choices=(*ALIASES, *CANDIDATES, "selected-dlqr"))
    parser.add_argument("--selection", type=Path, help="selection.json from matched study")
    parser.add_argument("--slow", type=float, default=2.)
    args = parser.parse_args()
    if not math.isfinite(args.slow) or args.slow <= 0:
        parser.error("--slow must be positive and finite")
    if "selected-dlqr" in args.controllers and args.selection is None:
        parser.error("selected-dlqr requires --selection PATH/selection.json")
    case = CASES[args.case]
    matrices, radii = build_gains()
    model = standing_model("wrench", "planted").discretize(DT)
    candidates, candidate_radii, _ = candidate_gains(model.A, model.B)
    matrices.update(candidates)
    radii.update(candidate_radii)
    if args.selection is not None:
        try:
            selected_label = verify_selection(args.selection, matrices)
        except (KeyError, ValueError, OSError) as error:
            parser.error(f"cannot use selection: {error}")
        radii[selected_label] = float(np.max(np.abs(np.linalg.eigvals(
            model.A - model.B @ matrices[selected_label]))))
    else:
        selected_label = None
    print("SIMULATION ONLY | illustrative viewer, NOT benchmark data")
    print(f"Case {case.name}: {case.force_N:g} N {case.direction}, {case.delay_ms:g} ms delay, "
          f"{case.payload_kg:g} kg payload, offset {case.payload_x_m:g} m, "
          f"friction={case.friction_mu if case.friction_mu is not None else 'vendor'}")
    print(f"Push begins at simulated t={SETTLE:g} s, lasts {PUSH:g} s; "
          f"observe {OBSERVE:g} s from onset. Close each final viewer to continue.", flush=True)
    print("Do not drag or disturb the robot with the mouse if comparing the scripted pushes.", flush=True)
    for display in args.controllers:
        name = selected_label if display == "selected-dlqr" else ALIASES.get(display, display)
        print(f"\nOpening {display} ({name})", flush=True)
        if name in matrices:
            k = matrices[name]
            print(f"Direct gains: Kz={k[2,2]:.2f} N/m, Kvz={k[2,8]:.2f} N s/m, "
                  f"roll Kp={k[3,3]:.2f} N m/rad, roll Kd={k[3,9]:.2f} N m s/rad",
                  flush=True)
        stats = TraceStats()
        try:
            scene = load_model(case.payload_kg, case.payload_x_m)
            set_actual_friction(scene, case.friction_mu)
            row = push(scene, direction=case.direction, force=case.force_N,
                       delay=case.delay_ms / 1000, observe=OBSERVE, show=True,
                       slow=args.slow, trace=stats.add, **configuration(name, matrices, radii))
        except (ForcePlanError, ValueError, RuntimeError, FloatingPointError) as error:
            print(f"Viewer stopped: {error}", flush=True)
            continue
        row["status"] = classify(row)
        friction = stats.metrics(case.friction_mu)["friction_check"]
        if friction not in ("vendor_unmodified", "verified"):
            row["status"] = "friction_unverified"
        peak = row.get("peak_deg") if "prepush_base_z_m" in row else None
        peak_text = "n/a (before push)" if peak is None else f"{peak:.2f} deg"
        print(f"{row['status']} | peak relative tilt {peak_text} | "
              f"final height error {row['final_height_error_mm']:.2f} mm | "
              f"final roll {row['final_roll_deg']:.2f} deg | "
              f"final pitch {row['final_pitch_deg']:.2f} deg | "
              f"standing={standing_again(row)} survived={survived(row)}", flush=True)
        if not row.get("completed"):
            print("Stopped/incomplete endpoint; not a steady-state result.", flush=True)


if __name__ == "__main__":
    main()
