"""Reproduce selected known failure and success cases with full traces. Simulation only."""
import argparse
import csv
import hashlib
import json
import platform
import subprocess
from pathlib import Path

from controllers.qp_diagnostics import ForcePlanError
from experiments.lqr_v2_axis_study import options
from experiments.lqr_v2_gain_study import classify
from experiments.lqr_v3_validation import (CASES, PROFILES, TraceStats, ValidationCase,
                                         set_actual_friction)
from experiments.push_limit import metadata, standing_again, survived
from models.go2_params import GO2_XML
from simulation.pd_standing import ROOT, SCENE
from simulation.push_test import DT, load_model, push

def pick(name):
    return next(c for c in CASES if c.name == name)

JOBS = tuple((pick(name), "v3_candidate") for name in (
    "center_delay_32ms", "center_delay_34ms", "center_delay_38ms",
    "combined_low_mu", "front_7kg", "forward_240N_22ms")) + (
    (pick("forward_240N_22ms"), "v2_original"),
    (ValidationCase("archived_backward_580N", "historical", "backward", 580., 0.), "v2_original"),
    (ValidationCase("archived_forward_480N", "historical", "forward", 480., 0.), "v2_original"),
)


def git_output(path, *args):
    try:
        return subprocess.run(["git", "-C", str(path), *args], capture_output=True,
                              text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


def provenance():
    info = metadata() | {"python_version": platform.python_version(),
                         "platform": platform.platform()}
    for prefix, root in (("repo", ROOT), ("vendor", ROOT / "unitree_mujoco")):
        info[prefix + "_full_commit"] = git_output(root, "rev-parse", "HEAD")
        info[prefix + "_worktree_status"] = git_output(root, "status", "--porcelain")
    for name, path in (("scene", SCENE), ("robot_xml", GO2_XML)):
        info[name + "_path"] = str(path)
        info[name + "_sha256"] = hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None
    return info


def trace_summary(samples):
    """Post-onset observed contact durations; works on truncated/failed traces."""
    post = [r for r in samples if r["time_s"] > 0.]
    streak = longest = 0
    for r in post:
        streak = streak + 1 if r["contacts"] == 0 else 0
        longest = max(longest, streak)
    return dict(trace_postpush_duration_s=len(post)*DT,
                trace_partial_contact_s=sum(r["contacts"] < 4 for r in post)*DT,
                trace_zero_foot_contact_s=sum(r["contacts"] == 0 for r in post)*DT,
                trace_max_continuous_zero_foot_contact_s=longest*DT,
                trace_nonfoot_world_contact_s=sum(r["nonfoot_world_contacts"] > 0 for r in post)*DT)


def write_csv(path, rows):
    if not rows:
        return
    with path.open("x", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        writer.writeheader()
        writer.writerows(rows)


def run(case, label, output, stance_only_bounds=False):
    variant = label + "_stance_bounds" if stance_only_bounds else label
    folder = output / f"{case.name}__{variant}"
    folder.mkdir()
    profile = next(p for p in PROFILES if p.name == label)
    row = vars(case).copy() | {"controller": variant, "base_controller": label,
                               "stance_only_bounds": stance_only_bounds, "dt_s": DT}
    samples, stats = [], TraceStats()

    def collect(sample):
        samples.append(sample)
        stats.add(sample)

    try:
        model = load_model(case.payload_kg, case.payload_x_m)
        set_actual_friction(model, case.friction_mu)
    except (RuntimeError, ValueError, FloatingPointError) as e:
        return row | {"status":"setup_error", "error":str(e), "standing_again":False, "survived":False}
    try:
        result = push(model, direction=case.direction, force=case.force_N,
                      delay=case.delay_ms/1000, trace=collect,
                      **options(profile, stance_only_bounds=stance_only_bounds))
        row.update(result, status=classify(result))
        if "prepush_base_z_m" not in result:
            row.pop("peak_deg", None)
    except ForcePlanError as e:
        e.save(folder / "qp_failure.npz", case=case.name, controller=variant)
        row.update(status="controller_stop", error=str(e), qp_capture=str(folder / "qp_failure.npz"))
    except (RuntimeError, ValueError, FloatingPointError) as e:
        row.update(status="controller_stop", error=str(e))
    row.update(stats.metrics(case.friction_mu), **trace_summary(samples))
    row["simulation_status"] = row["status"]
    if row["friction_check"] not in ("verified", "vendor_unmodified"):
        row["status"] = "friction_unverified"
    row["standing_again"] = standing_again(row)  # historical endpoint only
    row["survived"] = survived(row)
    write_csv(folder / "trace.csv", samples)
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True, help="new diagnostic directory")
    p.add_argument("--stance-bounds-comparison", action="store_true",
                   help="run each legacy case and its corrected stance-only comparison")
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=False)
    info = provenance()
    with (a.output / "provenance.json").open("x", encoding="utf-8") as f:
        json.dump(info, f, indent=2)
    rows = []
    modes = (False, True) if a.stance_bounds_comparison else (False,)
    print(f"SIMULATION ONLY | {len(JOBS)*len(modes)} diagnostic runs; "
          "fixed K, SLSQP, swing gains and allocator weights.")
    for case, label in JOBS:
        for mode in modes:
            row = run(case, label, a.output, stance_only_bounds=mode)
            rows.append(row)
            print(f"{case.name:26s} {row['controller']:30s} {row['status']:20s} "
                  f"stood={row['standing_again']} "
                  f"zero-foot={row.get('trace_zero_foot_contact_s', 0):.3f}s "
                  f"longest={row.get('trace_max_continuous_zero_foot_contact_s', 0):.3f}s", flush=True)
    write_csv(a.output / "summary.csv", rows)
    print(f"Saved traces, QP captures, summary and provenance in {a.output}")
    print("Contact loss (<4 feet) is NOT flight; even zero foot contacts may coincide with other ground contact.")


if __name__ == "__main__":
    main()
