"""Matched PD and V2 LQR axis-selective tuning screen. Simulation only."""
import argparse
import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from controllers.wrench_lqr import STATE_SCALE, WRENCH_SCALE, discrete_lqr
from experiments.lqr_v2_gain_study import QUICK as PREVIOUS_CASES, classify
from experiments.push_limit import metadata, standing_again, survived
from models.standing_model import standing_model
from simulation.lqr_robustness import Scenario
from simulation.lqr_v2 import VERSION_2, WrenchLQR2
from simulation.push_test import DT, KD, KP, PUSH, load_model, push


@dataclass(frozen=True)
class Profile:
    name: str
    force_scales: tuple[float, float, float] | None = None
    pd_gains: tuple[float, float] | None = None


PROFILES = (
    Profile("pd_original", pd_gains=(KP, KD)),
    Profile("pd_tuned", pd_gains=(60., 2.)),
    Profile("v2_original", (1., 1., 1.)),
    Profile("v2_all_tuned", (4., 4., 4.)),
    Profile("v2_vertical_tuned", (1., 1., 4.)),
)

# Preserve all ten previous cases. Add a finer loaded-delay sweep.
# All delays are multiples of the original 2 ms simulation step.
CASES = PREVIOUS_CASES + tuple(
    Scenario(f"center_delay_{delay}ms", "left", 60, delay, 5)
    for delay in (16, 20, 22, 24, 26, 28)
)


def axis_scales(factors):
    """Copy Riccati scales; leave Q, moment weights and allocator untouched."""
    factors = np.asarray(factors, dtype=float)
    if factors.shape != (3,) or not np.all(np.isfinite(factors)) or np.any(factors <= 0):
        raise ValueError("need three positive finite force-scale factors")
    q, r = STATE_SCALE.copy(), WRENCH_SCALE.copy()
    r[:3] *= factors
    return q, r


def controller_factory(profile, *, stance_only_bounds=False):
    if profile.force_scales is None or profile.pd_gains is not None:
        raise ValueError("expected an LQR profile")
    q, r = axis_scales(profile.force_scales)

    def build(model, data):
        ctrl = (WrenchLQR2(model, data, VERSION_2, stance_only_bounds=True)
                if stance_only_bounds else WrenchLQR2(model, data, VERSION_2))
        if tuple(profile.force_scales) != (1., 1., 1.):
            system = standing_model("wrench", "planted").discretize(DT)
            ctrl.K = discrete_lqr(system.A, system.B, q, r)
            ctrl.radius = np.max(np.abs(np.linalg.eigvals(system.A - system.B @ ctrl.K)))
        return ctrl

    return build


def options(profile, *, stance_only_bounds=False):
    if profile.pd_gains is not None:
        if profile.force_scales is not None or stance_only_bounds:
            raise ValueError("PD profile cannot use LQR force-allocation options")
        kp, kd = profile.pd_gains
        return dict(gravity=True, kp=kp, kd=kd)
    return dict(gravity=False, controller_factory=controller_factory(profile,
                                                                     stance_only_bounds=stance_only_bounds))


def run_case(case, profile):
    sx, sy, sz = profile.force_scales or (None, None, None)
    kp, kd = profile.pd_gains or (None, None)
    row = vars(case).copy() | dict(
        controller=profile.name, architecture="pd" if profile.pd_gains else "v2",
        force_scale_x=sx, force_scale_y=sy, force_scale_z=sz, kp=kp, kd=kd,
        dt_s=DT, impulse_Ns=case.force_N * PUSH,
    )
    try:
        result = push(load_model(case.payload_kg, case.payload_x_m),
                      direction=case.direction, force=case.force_N,
                      delay=case.delay_ms / 1000, **options(profile))
    except (RuntimeError, ValueError, FloatingPointError) as error:
        return row | dict(status="controller_stop", survived=False,
                          standing_again=False, error=str(error))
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
    print(f"{row['name']:24s} {row['controller']:18s} "
          f"{val('peak_deg'):>7s} {val('final_height_error_mm'):>9s} "
          f"{val('final_pitch_deg'):>8s} {str(row['standing_again']):>7s} "
          f"{row['status']}", flush=True)
    if row.get("error"):
        print("  " + row["error"], flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, required=True, help="new output CSV (never overwrites)")
    args = parser.parse_args()
    if args.csv.exists():
        parser.error("CSV already exists; choose a new path")
    args.csv.parent.mkdir(parents=True, exist_ok=True)
    info = metadata()
    rows = []
    print(f"SIMULATION ONLY | {len(CASES)} scenarios x {len(PROFILES)} controllers"
          f" = {len(CASES) * len(PROFILES)} runs")
    print("scenario                 controller           peak°  height mm   pitch°   stands status")
    for case in CASES:
        for profile in PROFILES:
            row = run_case(case, profile) | info
            rows.append(row)
            show(row)
    fields = list(dict.fromkeys(k for row in rows for k in row))
    with args.csv.open("x", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    print("\nRecovered tilt / stood again / survived, one trial per condition:")
    for profile in PROFILES:
        rr = [r for r in rows if r["controller"] == profile.name]
        print(f"{profile.name:18s} "
              f"{sum(r['status']=='tilt_recovered' for r in rr)}/{len(rr)}  "
              f"{sum(r['standing_again'] for r in rr)}/{len(rr)}  "
              f"{sum(r['survived'] for r in rr)}/{len(rr)}")
    print("\nCentered 5 kg, 60 N left push: standing / survived by delay")
    print(f"{'controller':18s} " + " ".join(f"{d:>6g}" for d in (10, 16, 20, 22, 24, 26, 28, 30)))
    for profile in PROFILES:
        selected = {r["delay_ms"]: r for r in rows
                    if r["controller"] == profile.name and r["payload_kg"] == 5
                    and r["payload_x_m"] == 0 and r["force_N"] == 60
                    and r["direction"] == "left"}
        print(f"{profile.name:18s} " + " ".join(
            f"{int(selected[d]['standing_again'])}/{int(selected[d]['survived']):<4d}"
            for d in (10, 16, 20, 22, 24, 26, 28, 30)))
    print(f"CSV: {args.csv}")
    print("Standing again: no fall/rattling/stop, final roll/pitch <= 5 deg, abs(height error) <= 30 mm.")
    print("Height and pitch of prematurely stopped cases are not steady-state measurements.")
    print("Simulation screen only; no hardware approval or statistical reliability claim.")


if __name__ == "__main__":
    main()

