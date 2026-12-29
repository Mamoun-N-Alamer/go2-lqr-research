"""Frozen vertical-tuned V2 candidate: new matched robustness cases, simulation only."""
import argparse
import csv
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from experiments.lqr_v2_axis_study import Profile, options
from experiments.lqr_v2_gain_study import classify
from experiments.push_limit import metadata, standing_again, survived
from models.go2_params import load_params
from simulation.push_test import DT, OBSERVE, PUSH, load_model, push

# Freeze the profiles before running any validation.
PROFILES = (
    Profile("pd_original", pd_gains=(80., 2.)),
    Profile("pd_tuned", pd_gains=(60., 2.)),
    Profile("v2_original", (1., 1., 1.)),
    Profile("v2_all_tuned", (4., 4., 4.)),
    Profile("v3_candidate", (1., 1., 4.)),
)


@dataclass(frozen=True)
class ValidationCase:
    name: str
    group: str
    direction: str
    force_N: float
    delay_ms: float
    payload_kg: float = 0.
    payload_x_m: float = 0.
    friction_mu: float | None = None  # None: unmodified vendor scene


CASES = (
    # Extend the previous loaded delay sweep; do not repeat its endpoints.
    *(ValidationCase(f"center_delay_{d}ms", "delay", "left", 60, d, 5)
      for d in (32, 34, 36, 38, 40, 42)),
    # New masses, positive/negative payload offsets, and a heavy static case.
    *(ValidationCase(f"center_{m}kg", "payload", "left", 60, 16, m)
      for m in (3, 7, 9)),
    ValidationCase("front_7kg", "payload", "forward", 60, 16, 7, .15),
    ValidationCase("rear_7kg", "payload", "backward", 60, 16, 7, -.15),
    ValidationCase("static_9kg", "payload", "left", 0, 16, 9),
    # One-factor contact change: identical disturbance for all six coefficients.
    ValidationCase("friction_vendor", "friction", "right", 90, 18, 3),
    *(ValidationCase(f"friction_{mu:.2f}", "friction", "right", 90, 18, 3,
                     friction_mu=mu) for mu in (.15, .25, .40, .60, .80)),
    # New push magnitudes and timings, including the opposite lateral direction.
    ValidationCase("left_200N", "strong_push", "left", 200, 14),
    ValidationCase("right_200N", "strong_push", "right", 200, 14),
    ValidationCase("forward_260N", "strong_push", "forward", 260, 14),
    ValidationCase("backward_340N", "strong_push", "backward", 340, 14),
    ValidationCase("forward_240N_22ms", "strong_push", "forward", 240, 22),
    # Combined model mismatch and disturbance.
    ValidationCase("combined_low_mu", "combined", "right", 140, 24, 3, 0., .25),
    ValidationCase("combined_front", "combined", "forward", 100, 28, 7, .15, .40),
    ValidationCase("combined_rear", "combined", "backward", 140, 24, 7, -.15, .60),
)
GROUPS = tuple(dict.fromkeys(case.group for case in CASES))


def set_actual_friction(model, mu):
    """Change simulation sliding friction, never the nominal controller model.

    Set both geoms' sliding coefficients, explicit pair coefficients, and the
    global override coefficients (used only if override is enabled). Retain
    torsional/rolling coefficients and all contact geometry.
    """
    if mu is None:
        return
    if not math.isfinite(mu) or mu <= 0:
        raise ValueError("friction must be positive and finite")
    model.geom_friction[:, 0] = mu
    model.pair_friction[:, :2] = mu
    model.opt.o_friction[:2] = mu


@dataclass
class TraceStats:
    max_all: float | None = None
    max_post: float | None = None
    near_limit_post: int = 0
    post_samples: int = 0
    contact_mu_min: float | None = None
    contact_mu_max: float | None = None
    contact_samples: int = 0

    def add(self, sample):
        peak = sample["applied_max_torque_fraction"]
        self.max_all = peak if self.max_all is None else max(self.max_all, peak)
        if sample["time_s"] > 0:  # first post-onset integrated sample
            self.max_post = peak if self.max_post is None else max(self.max_post, peak)
            self.near_limit_post += sample["applied_motors_ge_99pct"]
            self.post_samples += 1
        low, high = sample["foot_contact_mu_min"], sample["foot_contact_mu_max"]
        if low is not None and high is not None:
            self.contact_samples += 1
            self.contact_mu_min = low if self.contact_mu_min is None else min(self.contact_mu_min, low)
            self.contact_mu_max = high if self.contact_mu_max is None else max(self.contact_mu_max, high)

    def metrics(self, target_mu):
        if target_mu is None:
            check = "vendor_unmodified"
        elif not self.contact_samples:
            check = "no_contacts_observed"
        elif (math.isclose(self.contact_mu_min, target_mu, abs_tol=1e-8)
              and math.isclose(self.contact_mu_max, target_mu, abs_tol=1e-8)):
            check = "verified"
        else:
            check = "mismatch"

        return dict(applied_peak_fraction_all=self.max_all,
                    applied_peak_fraction_postpush=self.max_post,
                    applied_near_limit_motor_samples=self.near_limit_post,
                    applied_postpush_samples=self.post_samples,
                    observed_foot_mu_min=self.contact_mu_min,
                    observed_foot_mu_max=self.contact_mu_max,
                    observed_foot_contact_samples=self.contact_samples,
                    friction_check=check)


def run_case(case, profile, nominal_mu, show=False, slow=3.):
    sx, sy, sz = profile.force_scales or (None, None, None)
    kp, kd = profile.pd_gains or (None, None)
    row = vars(case).copy() | dict(controller=profile.name,
        architecture="pd" if profile.pd_gains else "v2",
        force_scale_x=sx, force_scale_y=sy, force_scale_z=sz, kp=kp, kd=kd,
        nominal_lqr_friction=nominal_mu if profile.force_scales is not None else None,
        dt_s=DT, impulse_Ns=case.force_N * PUSH)
    stats = TraceStats()
    try:
        model = load_model(case.payload_kg, case.payload_x_m)
        set_actual_friction(model, case.friction_mu)
    except (RuntimeError, ValueError, FloatingPointError) as error:
        return row | dict(status="setup_error", survived=False, standing_again=False,
                          protocol_valid=False, error=str(error))
    try:
        result = push(model, direction=case.direction, force=case.force_N,
                      delay=case.delay_ms / 1000, trace=stats.add,
                      show=show, slow=slow, **options(profile))
        row.update(result, status=classify(result))
        if "prepush_base_z_m" not in result:
            row.pop("peak_deg", None)
    except (RuntimeError, ValueError, FloatingPointError) as error:
        row.update(status="controller_stop", error=str(error))
    row.update(stats.metrics(case.friction_mu))
    row["protocol_valid"] = row["friction_check"] in ("verified", "vendor_unmodified")
    row["simulation_status"] = row["status"]
    if not row["protocol_valid"]:
        row["status"] = "friction_unverified"
    row["survived"] = survived(row)
    row["standing_again"] = standing_again(row)
    # Existing effort is the integral of squared applied torque, over post-onset time.
    # Only report time-normalized effort for completed, equal-duration observations.
    if (row["protocol_valid"] and row.get("completed")
            and math.isclose(row.get("observed_time_s", 0.), OBSERVE)
            and "effort" in row):
        row["rms_torque_Nm"] = math.sqrt(row["effort"] / (12 * OBSERVE))
    return row


def show_row(row):
    def val(key, factor=1.):
        a = row.get(key)
        return "-" if a is None else f"{a * factor:.2f}"
    print(f"{row['name']:24s} {row['controller']:16s} {val('peak_deg'):>7s} "
          f"{val('final_height_error_mm'):>9s} {val('final_pitch_deg'):>8s} "
          f"{val('applied_peak_fraction_postpush', 100):>8s} "
          f"{str(row['standing_again']):>7s} {row['status']}", flush=True)
    if row.get("error"):
        print("  " + row["error"], flush=True)


def report(rows, cases, profiles):
    print("\nValid / recovered tilt / stood again / survived:")
    for group in ("ALL", *dict.fromkeys(c.group for c in cases)):
        print(group)
        for profile in profiles:
            rr = [r for r in rows if r["controller"] == profile.name
                  and (group == "ALL" or r["group"] == group)]
            if not rr:
                continue
            n = len(rr)
            counts = (sum(r["protocol_valid"] for r in rr),
                      sum(r["status"] == "tilt_recovered" for r in rr),
                      sum(r["standing_again"] for r in rr),
                      sum(r["survived"] for r in rr))
            print(f"  {profile.name:16s} " + "  ".join(f"{k}/{n}" for k in counts))
    # Compare effort only for matched, valid, full-window rows; no fall-shortened
    # integral is included and the number of comparable pairs is explicit.
    pairs = {}
    for r in rows:
        if "rms_torque_Nm" in r:
            pairs.setdefault(r["name"], {})[r["controller"]] = r
    print("\nV3 vs tuned PD effort (matched valid full windows):")
    changes = []
    for pair in pairs.values():
        p, v = pair.get("pd_tuned"), pair.get("v3_candidate")
        if p is not None and v is not None and p["effort"] > 0:
            changes.append(100 * (v["effort"] / p["effort"] - 1))
    if changes:
        print(f"{len(changes)} matched pairs; mean casewise change {np.mean(changes):+.2f}%")
    else:
        print("No comparable pairs.")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, required=True, help="new output CSV (never overwrites)")
    parser.add_argument("--group", choices=("all", *GROUPS), default="all")
    parser.add_argument("--case", choices=[c.name for c in CASES])
    parser.add_argument("--controller", choices=[p.name for p in PROFILES])
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--slow", type=float, default=3.)
    args = parser.parse_args()
    if args.csv.exists():
        parser.error("CSV already exists; choose a new path")
    if not math.isfinite(args.slow) or args.slow <= 0:
        parser.error("slow must be positive and finite")
    cases = tuple(c for c in CASES if (args.group == "all" or c.group == args.group)
                  and (args.case is None or c.name == args.case))
    profiles = tuple(p for p in PROFILES if args.controller in (None, p.name))
    if not cases or (args.viewer and (len(cases) != 1 or len(profiles) != 1)):
        parser.error("select one case and one controller for viewer; select nonempty cases")
    args.csv.parent.mkdir(parents=True, exist_ok=True)
    info = metadata()
    nominal_mu = load_params().foot_friction
    rows = []
    print(f"SIMULATION ONLY | frozen candidate | {len(cases)} cases x {len(profiles)} profiles "
          f"= {len(cases) * len(profiles)} runs")
    print(f"LQR allocator nominal friction: {nominal_mu:g}; changes affect simulation only")
    print("scenario                 controller         peak°  height mm   pitch°  motor%   stands status")
    for case in cases:
        for profile in profiles:
            row = run_case(case, profile, nominal_mu, show=args.viewer, slow=args.slow) | info
            rows.append(row)
            show_row(row)
    fields = list(dict.fromkeys(key for row in rows for key in row))
    with args.csv.open("x", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)
    report(rows, cases, profiles)
    print(f"CSV: {args.csv}")
    print("Motor % is maximum APPLIED motor torque / its direction-specific limit, after push onset.")
    print("Standing: no fall/rattle/stop, final roll/pitch <= 5 deg, abs(height error) <= 30 mm.")
    print("Friction-unverified rows are invalid protocol observations, not controller failures.")
    print("Simulation only; no hardware approval or statistical reliability claim.")


if __name__ == "__main__":
    main()
