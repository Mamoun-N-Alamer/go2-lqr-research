"""Matched-budget full DLQR tuning versus frozen independent body PD."""
import argparse
import json
from pathlib import Path

from controllers.dlqr_tuning import PROFILES, candidate_gains, matched_metrics, select_candidate
from experiments.body_pd_pole_study import DEV, build_gains, run
from experiments.lqr_v3_validation import ValidationCase
from experiments.research_diagnostics import provenance, write_csv
from models.standing_model import standing_model
from simulation.push_test import DT

# Selected before these tests in the earlier pole-PD study, not re-tuned.
FROZEN_PD = "pole_pd_s1.3_z1.1"
ORIGINAL_LQR = "v3_lqr"
# New conditions, declared before any new candidate or validation simulation.
# Neither the previous 12 validation cases nor the seven development cases
# are reused. All conditions have one trial per controller.
VALIDATION = (
    ValidationCase("fresh_center_static_6kg", "payload", "left", 0, 30, 6),
    ValidationCase("fresh_center_static_8kg", "payload", "left", 0, 22, 8),
    ValidationCase("fresh_center_5kg_34ms", "payload_delay", "right", 57, 34, 5),
    ValidationCase("fresh_center_7kg_30ms", "payload_delay", "left", 50, 30, 7),
    ValidationCase("fresh_front_6kg", "offset_payload", "forward", 90, 24, 6, .10),
    ValidationCase("fresh_rear_8kg", "offset_payload", "backward", 85, 22, 8, -.10),
    ValidationCase("fresh_left_185N", "strong_push", "left", 185, 18),
    ValidationCase("fresh_right_180N", "strong_push", "right", 180, 14),
    ValidationCase("fresh_forward_250N", "strong_push", "forward", 250, 18),
    ValidationCase("fresh_backward_310N", "strong_push", "backward", 310, 20),
    ValidationCase("fresh_low_mu", "friction", "right", 115, 20, 4, 0., .32),
    ValidationCase("fresh_rear_low_mu", "combined", "backward", 105, 26, 5, -.10, .28),
)


def write_json(path, data):
    with path.open("x", encoding="utf-8") as file:
        json.dump(data, file, indent=2)
        file.write("\n")


def summarize(rows, labels):
    for label in labels:
        rr = [r for r in rows if r["controller"] == label]
        n = len(rr)
        counts = [sum(bool(r[k]) for r in rr)
                  for k in ("protocol_valid", "standing_again", "survived")]
        print(f"{label:24} " + "  ".join(f"{count}/{n}" for count in counts))



def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    out = args.output
    out.mkdir(parents=True, exist_ok=False)

    write_json(out / "provenance.json", provenance())
    # Exactly the earlier pole-PD development set and architecture. The
    # previous PD winner is regenerated from its fixed nominal parameters.
    previous_matrices, previous_radii = build_gains()
    nominal = standing_model("wrench", "planted").discretize(DT)
    matrices, radii, weights = candidate_gains(nominal.A, nominal.B)
    for k in (ORIGINAL_LQR, FROZEN_PD):
        matrices[k], radii[k] = previous_matrices[k], previous_radii[k]
    labels = tuple(p.name for p in PROFILES)
    write_json(out / "gains.json", dict(
        matrices={k: v.tolist() for k, v in matrices.items()},
        weights=weights, nominal_linear_radius=radii,
        profiles=[vars(p) for p in PROFILES], frozen_pd=FROZEN_PD,
        original_lqr=ORIGINAL_LQR, development_cases=[vars(c) for c in DEV],
        validation_cases=[vars(c) for c in VALIDATION],
        state_order=["dx", "dy", "dz", "roll", "pitch", "yaw",
                     "vx", "vy", "vz", "wx", "wy", "wz"],
        input_order=["Fx", "Fy", "Fz", "Mx", "My", "Mz"],
    ))
    print("SIMULATION ONLY | 42 development + 36 fresh validation = 78 runs")
    (out / "development").mkdir()
    rows = [run(c, k, matrices, radii, out / "development", "dev")
            for c in DEV for k in labels]
    write_csv(out / "development.csv", rows)
    winner, scores = select_candidate(rows, [c.name for c in DEV])
    print("\nDEVELOPMENT | valid / stood / survived:")
    summarize(rows, labels)
    for k, score in scores.items():
        print(k, score)
    print("Frozen selected DLQR:", winner, flush=True)
    write_json(out / "selection.json", dict(
        selected=winner, scores=scores,
        selection_rule="maximize standing, maximize survival, minimize capped mean peak; declared order",
        selected_gain=matrices[winner].tolist(), frozen_pd_gain=matrices[FROZEN_PD].tolist(),
        original_lqr_gain=matrices[ORIGINAL_LQR].tolist()))
    # No gain or criterion changes after selection; never rank on validation.
    (out / "validation").mkdir()
    variants = (ORIGINAL_LQR, FROZEN_PD, winner)
    validation = [run(c, k, matrices, radii, out / "validation", "val")
                  for c in VALIDATION for k in variants]
    write_csv(out / "validation.csv", validation)
    print("\nVALIDATION | valid / stood / survived:")
    summarize(validation, variants)
    if not all(r["protocol_valid"] for r in validation):
        raise RuntimeError("invalid validation protocol; inspect CSV before comparison")
    metrics = matched_metrics(validation, winner, FROZEN_PD)
    write_json(out / "matched_metrics.json", metrics)
    print("\nSelected DLQR vs frozen independent body PD | matched complete standing cases:")
    print(json.dumps(metrics, indent=2))
    print("One trial per condition; no hardware approval or statistical reliability claim.")


if __name__ == "__main__":
    main()
