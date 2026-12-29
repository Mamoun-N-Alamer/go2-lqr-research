"""Matched all-foot reference-velocity ablation, simulation only.

Freeze the V3 gain and contact allocator; compare world velocity feedback
with the exact derivative of its existing moving horizontal reference.
No smoothing, contact-selection change, gain retune or hardware commands.
"""
import argparse
import json
from pathlib import Path

import mujoco
import numpy as np

from controllers.qp_diagnostics import ForcePlanError
from controllers.relative_velocity import (foot_geometry_velocities,
                                           relative_horizontal_state)
from controllers.wrench_lqr import discrete_lqr
from experiments.delay_response_study import FIELDS, OBSERVE, PROFILE
from experiments.lqr_v2_axis_study import axis_scales, options
from experiments.lqr_v2_gain_study import classify
from experiments.lqr_v3_validation import TraceStats, ValidationCase
from experiments.push_limit import standing_again, survived
from experiments.research_diagnostics import provenance, trace_summary, write_csv
from models.standing_model import standing_model
from simulation.lqr_v2 import VERSION_2, WrenchLQR2
from simulation.pd_standing import FEET
from simulation.push_test import DT, load_model, push


# Development screen. Declare all cases and variants before running.
CASES = (
    ValidationCase("nominal_10ms", "nominal", "left", 60, 10),
    ValidationCase("center_static_34ms", "payload", "left", 0, 34, 5),
    ValidationCase("center_60N_30ms", "delay", "left", 60, 30, 5),
    ValidationCase("center_59N_32ms", "delay", "left", 59, 32, 5),
    *(ValidationCase(f"center_{force}N_34ms", "boundary", "left", force, 34, 5)
      for force in (58, 59, 60)),
    ValidationCase("rear_5kg", "payload", "backward", 60, 10, 5, -.15),
    ValidationCase("left_180N", "strong", "left", 180, 10),
    ValidationCase("forward_220N", "strong", "forward", 220, 10),
    ValidationCase("backward_300N", "strong", "backward", 300, 10),
    ValidationCase("forward_240N_22ms", "strong", "forward", 240, 22),
)
VARIANTS = ("v3_world_velocity", "v3_relative_velocity")
TRACE_FIELDS = tuple(dict.fromkeys((*FIELDS,
    "desired_fx", "planned_fx", "desired_fy", "planned_fy",
    *(f"{foot}_{field}" for foot in FEET
      for field in ("x_m", "y_m", "normal_contact_N")))))


class RelativeVelocityLQR(WrenchLQR2):
    def state(self):
        x = super().state()
        feet_v = foot_geometry_velocities(self.model, self.data,
                                          self.foot_ids, mujoco.mj_jac)
        return relative_horizontal_state(x, feet_v)


def candidate_factory(model, data):
    # Exactly the V3 axes, nominal planted model and stance-bounds option.
    # Keep the original WrenchLQR2 gain construction and initialization order.
    ctrl = RelativeVelocityLQR(model, data, VERSION_2, stance_only_bounds=True)
    q, r = axis_scales(PROFILE.force_scales)
    system = standing_model("wrench", "planted").discretize(DT)
    ctrl.K = discrete_lqr(system.A, system.B, q, r)
    ctrl.radius = np.max(np.abs(np.linalg.eigvals(system.A - system.B @ ctrl.K)))
    return ctrl


def configuration(variant):
    if variant == VARIANTS[0]:
        return options(PROFILE, stance_only_bounds=True)
    if variant == VARIANTS[1]:
        return dict(gravity=False, controller_factory=candidate_factory)
    raise ValueError(f"unknown variant {variant}")


def run(case, variant, out):
    folder = out / f"{case.name}__{variant}"
    folder.mkdir()
    row = vars(case).copy() | dict(controller=variant, dt_s=DT,
        stance_only_bounds=True, observation_target_s=OBSERVE,
        relative_horizontal_velocity=(variant == VARIANTS[1]))
    traces, stats = [], TraceStats()

    def collect(sample):
        stats.add(sample)
        traces.append({k: sample[k] for k in TRACE_FIELDS if k in sample})

    try:
        result = push(load_model(case.payload_kg, case.payload_x_m),
                      direction=case.direction, force=case.force_N,
                      delay=case.delay_ms/1000, observe=OBSERVE,
                      trace=collect, **configuration(variant))
        row.update(result, status=classify(result))
        if "prepush_base_z_m" not in result:
            row.pop("peak_deg", None)
    except ForcePlanError as error:
        error.save(folder / "qp_failure.npz", case=case.name, controller=variant)
        row.update(status="controller_stop", error=str(error))
    except (RuntimeError, ValueError, FloatingPointError) as error:
        row.update(status="controller_stop", error=str(error))
    row.update(stats.metrics(None), **trace_summary(traces))
    row["standing_again"] = standing_again(row)
    row["survived"] = survived(row)
    write_csv(folder / "trace.csv", traces)
    print(f"{case.name:24} {variant:23} {row['status']:19} "
          f"stood={row['standing_again']} peak={row.get('peak_deg', float('nan')):.3f}",
          flush=True)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, type=Path)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/"provenance.json").write_text(json.dumps(provenance(), indent=2))
    print(f"SIMULATION ONLY | {len(CASES)} cases x {len(VARIANTS)} variants")
    rows = [run(case, variant, args.output) for case in CASES for variant in VARIANTS]
    write_csv(args.output/"summary.csv", rows)
    for variant in VARIANTS:
        subset = [r for r in rows if r["controller"] == variant]
        print(variant, "stood / survived:",
              sum(r["standing_again"] for r in subset),
              "/", sum(r["survived"] for r in subset), "of", len(subset))
    print("One trial per condition. A development screen, not hardware approval.")


if __name__ == "__main__":
    main()
