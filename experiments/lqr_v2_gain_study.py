"""PROPOSED experiment: architecture x gain tuning; simulation only.

Compare four variants with identical initial conditions and disturbances.
Neither existing controller is edited. The tuned variant changes only Riccati
force scales (not nominal weight support, moment scales or allocator weights).
"""
import argparse
import csv
import math
from dataclasses import dataclass
from itertools import product
from pathlib import Path

import numpy as np

from controllers.wrench_lqr import discrete_lqr
from experiments.gain_tuning import lqr_scales
from experiments.push_limit import metadata, standing_again, survived
from models.standing_model import standing_model
from simulation.lqr_robustness import Scenario
from simulation.lqr_standing import WrenchLQR
from simulation.lqr_v2 import VERSION_2, WrenchLQR2
from simulation.push_test import DT, PUSH, load_model, push


@dataclass(frozen=True)
class Variant:
    name: str
    architecture: str
    force_scale: float


VARIANTS = (
    Variant("v1_original", "v1", 1.0),
    Variant("v1_tuned", "v1", 4.0),
    Variant("v2_original", "v2", 1.0),
    Variant("v2_tuned", "v2", 4.0),
)

# Fixed before running. Include static unknown-load cases (no push),
# nominal and loaded 60 N cases, strong pushes and delay stress.
QUICK = (
    Scenario("nominal_10ms", "left", 60, 10),
    Scenario("center_static", "left", 0, 10, 5),
    Scenario("rear_static", "left", 0, 10, 5, -.15),
    Scenario("center_push", "left", 60, 10, 5),
    Scenario("rear_push", "backward", 60, 10, 5, -.15),
    Scenario("center_delay_30ms", "left", 60, 30, 5),
    Scenario("left_strong", "left", 180, 10),
    Scenario("forward_strong", "forward", 220, 10),
    Scenario("backward_strong", "backward", 300, 10),
    Scenario("forward_strong_delay", "forward", 220, 20),
)


def cases(full=False):
    if not full:
        return QUICK
    regular = tuple(
        Scenario(f"{label}_{direction}_{delay}ms", direction, 60, delay, mass, px)
        for (label, mass, px), direction, delay in product(
            (("nominal", 0., 0.), ("center", 5., 0.), ("rear", 5., -.15)),
            ("left", "forward", "backward"),
            (0, 10, 16, 18, 20, 22, 24, 26, 28, 30),
        )
    )
    # Add only new protocols, not duplicates of regular 60 N cases.
    return regular + tuple(c for c in QUICK if c.force_N != 60)


def controller_factory(variant):
    """Construct original controller architecture with a fixed gain choice."""
    if variant.architecture not in ("v1", "v2") or variant.force_scale not in (1., 4.):
        raise ValueError("unknown architecture or force scale")

    def build(model, data):
        if variant.architecture == "v1":
            ctrl = WrenchLQR(model, data)
        else:
            ctrl = WrenchLQR2(model, data, VERSION_2)
        if variant.force_scale != 1.:
            system = standing_model("wrench", "planted").discretize(DT)
            q_scale, r_scale = lqr_scales(("force", variant.force_scale))
            ctrl.K = discrete_lqr(system.A, system.B, q_scale, r_scale)
            ctrl.radius = np.max(np.abs(np.linalg.eigvals(system.A - system.B @ ctrl.K)))
        return ctrl

    return build


def classify(result):
    if result["fell"]:
        return "fall"
    if not result["completed"]:
        return "incomplete"
    if result["rattling"]:
        return "rattling"
    return ("tilt_recovered" if math.isfinite(result.get("recovery_s", math.inf))
            else "tilt_not_recovered")


def run_case(case, variant):
    row = vars(case).copy() | {
        "controller": variant.name, "architecture": variant.architecture,
        "force_scale": variant.force_scale, "dt_s": DT,
        "impulse_Ns": case.force_N * PUSH,
    }
    try:
        result = push(load_model(case.payload_kg, case.payload_x_m), False,
                      case.direction, case.force_N, delay=case.delay_ms / 1000,
                      controller_factory=controller_factory(variant))
    except (RuntimeError, ValueError, FloatingPointError) as error:
        return row | {"status": "controller_stop", "survived": False,
                      "standing_again": False, "error": str(error)}
    row.update(result, status=classify(result))
    if "prepush_base_z_m" not in result:
        row.pop("peak_deg", None)
    row["survived"] = survived(row)
    row["standing_again"] = standing_again(row)
    return row


def show(row):
    def val(key):
        value = row.get(key)
        return "-" if value is None else f"{value:.2f}"
    print(f"{row['name']:24s} {row['controller']:12s} {val('peak_deg'):>7s} "
          f"{val('final_height_error_mm'):>9s} {val('final_pitch_deg'):>8s} "
          f"{str(row['standing_again']):>7s} {row['status']}", flush=True)
    if "error" in row:
        print("  " + row["error"], flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--full", action="store_true", help="extended grid plus strong/static cases")
    parser.add_argument("--csv", type=Path, required=True, help="new output CSV (never overwrites)")
    args = parser.parse_args()
    if args.csv.exists():
        parser.error("CSV already exists; choose a new path")
    args.csv.parent.mkdir(parents=True, exist_ok=True)
    info = metadata()
    rows = []
    print(f"SIMULATION ONLY | {len(cases(args.full)) * len(VARIANTS)} runs")
    print("scenario                 controller     peak°  height mm   pitch°   stands status")
    for case in cases(args.full):
        for variant in VARIANTS:
            row = run_case(case, variant) | info
            rows.append(row)
            show(row)
    fields = list(dict.fromkeys(k for r in rows for k in r))
    with args.csv.open("x", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    print("\nRecovered tilt / stood again / survived, one trial per condition:")
    for variant in VARIANTS:
        rr = [r for r in rows if r["controller"] == variant.name]
        print(f"{variant.name:12s} "
              f"{sum(r['status']=='tilt_recovered' for r in rr)}/{len(rr)}  "
              f"{sum(r['standing_again'] for r in rr)}/{len(rr)}  "
              f"{sum(r['survived'] for r in rr)}/{len(rr)}")
    print(f"CSV: {args.csv}")
    print("Standing-again criterion: no fall/rattling/stop, final roll/pitch <= 5 deg and height error <= 30 mm.")
    print("The study is a simulation screen, not hardware approval or a probability estimate.")


if __name__ == "__main__":
    main()
