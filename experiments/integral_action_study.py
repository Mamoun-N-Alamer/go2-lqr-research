"""Does integral action remove the load error without more falls?

The cases, the choice of Ti and the success limits follow docs/integral_action_plan.md.
They were written before any of these runs.

Watch:   python -m experiments.integral_action_study --show v3 --ti 1 --case rear_5kg
Step 1:  python -m experiments.integral_action_study --choose results/integral_action
Step 2:  python -m experiments.integral_action_study --test results/integral_action
"""
import argparse
import json
from multiprocessing import Pool
from pathlib import Path

import numpy as np

from controllers.qp_diagnostics import ForcePlanError
from experiments.body_pd_pole_study import DEV
from experiments.body_pd_study import configuration
from experiments.delay_response_study import OBSERVE
from experiments.lqr_v2_gain_study import classify
from experiments.lqr_v3_validation import TraceStats, ValidationCase, set_actual_friction
from experiments.matched_dlqr_failure_study import CONTROLLERS, frozen_gains, relative_paths
from experiments.push_limit import (MAX_FINAL_TILT, MAX_HEIGHT_ERROR, standing_again,
                                    survived)
from experiments.research_diagnostics import provenance, write_csv
from simulation.integral_action import with_integral
from simulation.push_test import load_model, push

BASES = {name: CONTROLLERS[name] for name in ("v3", "body-pd")}
TIMES = (0.5, 1.0, 2.0)  # integral times in s, in the declared order
LOADS = tuple(ValidationCase(name, "load", "left", 0, delay, mass, x) for name, delay, mass, x in (
    ("load_none", 16, 0, 0), ("load_3kg", 8, 3, 0), ("load_7kg", 16, 7, 0),
    ("load_9kg", 12, 9, 0), ("load_5kg_front", 8, 5, .14), ("load_9kg_front", 16, 9, .10),
    ("load_7kg_rear", 16, 7, -.08), ("load_9kg_rear", 16, 9, -.10)))
GROUPS = {  # direction, delay in ms, load in kg, load position in m, friction, strengths in N
    "left": ("left", 8, 0, 0, None, range(100, 191, 10)),
    "right_4kg": ("right", 16, 4, 0, None, range(100, 191, 10)),
    "forward": ("forward", 12, 0, 0, None, range(160, 401, 30)),
    "backward": ("backward", 12, 0, 0, None, range(160, 401, 30)),
    "forward_6kg": ("forward", 20, 6, .08, None, range(100, 341, 30)),
    "backward_6kg_low_mu": ("backward", 20, 6, -.08, .34, range(60, 201, 20)),
}
# Follow-up, added after step 2: in five groups no run fell, so the strengths were too low
# to find a cost. It is reported separately and does not change the verdict.
BEYOND = {"left": range(200, 261, 10), "right_4kg": range(200, 271, 10),
          "forward": range(430, 641, 30), "backward": range(430, 641, 30),
          "forward_6kg": range(255, 276, 5), "backward_6kg_low_mu": range(220, 361, 20)}


def push_cases(strengths):
    return tuple(ValidationCase(f"push_{group}_{force}N", group, direction, force, delay, mass, x, mu)
                 for group, (direction, delay, mass, x, mu, _) in GROUPS.items()
                 for force in strengths[group])


PUSHES = push_cases({group: values[-1] for group, values in GROUPS.items()})
DEMO = ValidationCase("demo_2kg", "demo", "left", 0, 0, 2)  # not in either step

# Success limits, fixed before any run.
LOAD_HEIGHT_MM, LOAD_TILT_DEG = 2.0, 0.5
LOST_PER_GROUP, LOST_IN_TOTAL = 1, 2


def simulate(case, base, ti, matrices, radii, observe=OBSERVE, show=False, slow=1.0):
    """Run one case with controller `base`. ti=None means no integral action."""
    model = load_model(case.payload_kg, case.payload_x_m)
    set_actual_friction(model, case.friction_mu)
    setup = configuration(BASES[base], matrices, radii)
    if ti is not None:
        setup["controller_factory"] = with_integral(setup["controller_factory"], ti)
    stats = TraceStats()
    absolute = [0.0]

    def collect(sample):
        stats.add(sample)
        if sample["time_s"] > 0:
            absolute[0] = max(absolute[0], abs(sample["roll_deg"]), abs(sample["pitch_deg"]))

    row = vars(case).copy() | dict(controller=base, ti_s=ti)
    try:
        result = push(model, direction=case.direction, force=case.force_N,
                      delay=case.delay_ms / 1000, observe=observe, trace=collect,
                      show=show, slow=slow, **setup)
        row.update(result, status=classify(result))
    except ForcePlanError as error:
        row.update(status="controller_stop", error=str(error))
    row.update(stats.metrics(case.friction_mu))
    # Tilt from level. `peak_deg` is measured from the pose before the push, and
    # integral action may still be correcting that pose when the push starts.
    row["peak_absolute_tilt_deg"] = absolute[0]
    if row["friction_check"] not in ("verified", "vendor_unmodified"):
        raise RuntimeError(f"{case.name}: the friction check failed")
    row["standing_again"], row["survived"] = standing_again(row), survived(row)
    return row


def job(arguments):
    return simulate(*arguments)


def final_error(row):
    """Largest final error as a fraction of the standing limits. 1 if not standing."""
    if not row["standing_again"]:
        return 1.0
    return max(abs(row["final_height_error_mm"]) / MAX_HEIGHT_ERROR,
               abs(row["final_roll_deg"]) / MAX_FINAL_TILT,
               abs(row["final_pitch_deg"]) / MAX_FINAL_TILT)


def score(rows):
    """Smaller is better: most standing, then most survived, then smallest mean final error."""
    if not rows:
        raise ValueError("no runs to score")
    return (-sum(r["standing_again"] for r in rows), -sum(r["survived"] for r in rows),
            float(np.mean([final_error(r) for r in rows])))


def choose(rows, base):
    """Best integral time for one controller. Needs one development run per time and case."""
    mine = [r for r in rows if r["controller"] == base and r["ti_s"] is not None]
    expected = {(c.name, ti) for c in DEV for ti in TIMES}
    if len(mine) != len(expected) or {(r["name"], r["ti_s"]) for r in mine} != expected:
        raise ValueError(f"the development runs of {base} are incomplete")
    scores = {ti: score([r for r in mine if r["ti_s"] == ti]) for ti in TIMES}
    return min(TIMES, key=scores.get), scores


def verdict(rows, base):
    """Apply the three success limits to one controller."""
    mine = {(r["name"], r["ti_s"] is not None): r for r in rows if r["controller"] == base}
    loads = [mine[c.name, True] for c in LOADS]
    loads_ok = all(r["standing_again"] and abs(r["final_height_error_mm"]) <= LOAD_HEIGHT_MM
                   and max(abs(r["final_roll_deg"]), abs(r["final_pitch_deg"])) <= LOAD_TILT_DEG
                   for r in loads)
    lost = {group: sum(int(mine[c.name, False]["standing_again"])
                       - int(mine[c.name, True]["standing_again"])
                       for c in PUSHES if c.group == group) for group in GROUPS}
    return {"loads": loads_ok, "each_group": max(lost.values()) <= LOST_PER_GROUP,
            "total": sum(lost.values()) <= LOST_IN_TOTAL, "lost_per_group": lost}


def run_all(jobs):
    with Pool(12) as pool:
        return pool.map(job, jobs, chunksize=1)


def choose_stage(folder, matrices, radii):
    folder.mkdir(parents=True, exist_ok=False)
    info = relative_paths(provenance())
    rows = run_all([(c, base, ti, matrices, radii)
                    for c in DEV for base in BASES for ti in (None, *TIMES)])
    write_csv(folder / "development.csv", rows)
    selection = {}
    for base in BASES:
        best, scores = choose(rows, base)
        selection[base] = best
        print(base, "chosen Ti:", best, "s; scores:", scores)
    (folder / "provenance.json").write_text(json.dumps(info, indent=2) + "\n")
    (folder / "selection.json").write_text(json.dumps(selection, indent=2) + "\n")


def beyond_stage(folder, matrices, radii):
    path = folder / "beyond.csv"
    if path.exists():
        raise FileExistsError(path)
    selection = json.loads((folder / "selection.json").read_text())
    write_csv(path, run_all([(c, base, ti, matrices, radii) for c in push_cases(BEYOND)
                             for base in BASES for ti in (None, selection[base])]))


def test_stage(folder, matrices, radii):
    if (folder / "test.csv").exists():
        raise FileExistsError("the test has already been run")
    selection = json.loads((folder / "selection.json").read_text())
    rows = run_all([(c, base, ti, matrices, radii) for c in (*LOADS, *PUSHES)
                    for base in BASES for ti in (None, selection[base])])
    write_csv(folder / "test.csv", rows)
    verdicts = {base: verdict(rows, base) for base in BASES}
    (folder / "verdict.json").write_text(json.dumps(verdicts, indent=2) + "\n")
    print(json.dumps(verdicts, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    stage = parser.add_mutually_exclusive_group(required=True)
    stage.add_argument("--choose", type=Path, help="step 1, writes a new folder")
    stage.add_argument("--test", type=Path, help="step 2, uses the folder of step 1")
    stage.add_argument("--beyond", type=Path, help="follow-up with stronger pushes")
    stage.add_argument("--show", choices=BASES, help="watch one case, saves nothing")
    parser.add_argument("--case", choices=[DEMO.name, *(c.name for c in DEV)], default=DEMO.name,
                        help="case for --show; the cases of step 2 are left out on purpose")
    parser.add_argument("--ti", type=float, help="integral time in s for --show")
    parser.add_argument("--headless", action="store_true", help="with --show: print only")
    args = parser.parse_args()
    matrices, radii = frozen_gains()
    if args.choose:
        choose_stage(args.choose, matrices, radii)
    elif args.test:
        test_stage(args.test, matrices, radii)
    elif args.beyond:
        beyond_stage(args.beyond, matrices, radii)
    else:
        case = next(c for c in (DEMO, *DEV) if c.name == args.case)
        row = simulate(case, args.show, args.ti, matrices, radii, observe=6,
                       show=not args.headless)
        if row.get("stop_reason") == "viewer_closed":
            print("The window was closed before the run ended, so there is no result.")
            return
        if "final_height_error_mm" not in row:
            print(f"The controller stopped: {row['error']}")
            return
        print(f"{args.show}, {case.name}, "
              f"{'no integral' if args.ti is None else f'Ti {args.ti:g} s'}: "
              f"stood again: {'yes' if row['standing_again'] else 'no'}\n"
              f"  height error {row['prepush_height_error_mm']:.2f} mm after 2 s, "
              f"{row['final_height_error_mm']:.2f} mm at the end\n"
              f"  pitch {row['prepush_pitch_deg']:.2f} deg after 2 s, "
              f"{row['final_pitch_deg']:.2f} deg at the end")


if __name__ == "__main__":
    main()
