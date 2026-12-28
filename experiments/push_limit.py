"""Find the largest push that PD+gravity and LQR survive. Simulation only.

Two limits are reported:
- Survived: the run completes without a fall, lasting rattling or a controller stop.
- Standing again: it also ends within 5 deg of level and 30 mm of the nominal height.

Each search raises the force in 20 N steps until the first run that does not
survive, then tests two more 20 N steps, because a stronger push may still be
survived. It also tests 5 N steps below the first failure of each limit.
Every run is kept.

Run: python -m experiments.push_limit --direction left    (one direction, saves nothing)
     python -m experiments.push_limit                     (all directions, saves the results)
Add --no-view to skip the viewer.
"""
import argparse
import csv
import math
import os
import subprocess
from concurrent.futures import ProcessPoolExecutor
from importlib.metadata import version
from pathlib import Path

from experiments.control_effort import DIRECTIONS, LABELS, LQR, OUTPUT, PD
from simulation.lqr_robustness import Scenario, run_case
from simulation.pd_standing import ROOT
from simulation.push_test import PUSH

COARSE, FINE = 20, 5     # N
EXTRA = 2                # coarse steps tested above the first failure
MAX_FORCE = 600          # N
DELAYS = (0, 10)         # ms
WORKERS = max(1, (os.cpu_count() or 2) // 2)
MAX_FINAL_TILT = 5.0     # deg from level
MAX_HEIGHT_ERROR = 30.0  # mm from the nominal standing height


def survived(row):
    return row["status"] in ("tilt_recovered", "tilt_not_recovered")


def standing_again(row):
    return (survived(row)
            and max(abs(row["final_roll_deg"]), abs(row["final_pitch_deg"])) <= MAX_FINAL_TILT
            and abs(row["final_height_error_mm"]) <= MAX_HEIGHT_ERROR)


def search(run, max_force=MAX_FORCE):
    """Return {force: row} for every tested force. `run(force)` returns a row."""
    rows = {}
    stop = max_force
    for force in range(COARSE, max_force + 1, COARSE):
        if force > stop:
            break
        rows[force] = run(force)
        if stop == max_force and not survived(rows[force]):
            stop = min(max_force, force + EXTRA * COARSE)
    for passed in (survived, standing_again):
        first = limit(rows, passed)[1]
        if first is not None:
            for force in range(first - COARSE + FINE, first, FINE):
                if force > 0 and force not in rows:
                    rows[force] = run(force)
    return dict(sorted(rows.items()))


def limit(rows, passed=survived):
    """(largest force before the first failure, first failing force or None) in N."""
    largest = 0
    for force, row in sorted(rows.items()):
        if not passed(row):
            return largest, force
        largest = force
    return largest, None


def passed_above(rows, passed=survived):
    """Forces that passed although a smaller push failed."""
    first = limit(rows, passed)[1]
    return [f for f, row in rows.items() if first is not None and f > first and passed(row)]


def run_search(job):
    controller, direction, delay = job

    def run(force):
        row = run_case(Scenario("push_limit", direction, float(force), delay), controller)
        return row | {"impulse_Ns": force * PUSH}

    return job, search(run)


def describe_limit(rows, passed):
    """Limit in N, with "+" if no failure was found and passes above it in brackets."""
    largest, first = limit(rows, passed)
    above = passed_above(rows, passed)
    return (f"{largest}{'+' if first is None else ''}"
            + (f" (also {', '.join(map(str, above))})" if above else ""))


def git_revision(folder):
    try:
        return subprocess.run(["git", "-C", str(folder), "rev-parse", "--short", "HEAD"],
                              capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def metadata():
    return {"commit": git_revision(ROOT),
            "unitree_mujoco_commit": git_revision(ROOT / "unitree_mujoco"),
            **{f"{name}_version": version(name) for name in ("mujoco", "numpy", "scipy")}}


def save_csv(results, path):
    extra = metadata()
    rows = [row | extra for search_rows in results.values() for row in search_rows.values()]
    fields = list(dict.fromkeys(name for row in rows for name in row))
    with open(path, "w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def table(results):
    lines = ["| Push | Delay [ms] | Controller | Standing again up to [N] | Survived up to [N] "
             "| At the standing limit: peak tilt [deg] | Body shift [mm] | Foot slip [mm] |",
             "|" + "---|" * 8]
    for (controller, direction, delay), rows in results.items():
        row = rows.get(limit(rows, standing_again)[0])
        values = ([f"{row['peak_deg']:.2f}", f"{row['body_shift_mm']:.0f}",
                   f"{row['foot_slip_mm']:.0f}"] if row else ["-"] * 3)
        lines.append("| " + " | ".join([
            direction, str(delay), LABELS[controller], describe_limit(rows, standing_again),
            describe_limit(rows, survived), *values]) + " |")
    return "\n".join(lines)


def report(results):
    data = metadata()
    return "\n".join([
        "# Experiment 6: largest push survived", "",
        "Generated by `python -m experiments.push_limit`. Simulation only. No load, "
        f"flat ground, push of {PUSH:g} s, 2 ms step, 4 s observed after the push starts.", "",
        "- Survived: the run completes without a fall, lasting rattling or a controller stop.",
        f"- Standing again: it also ends within {MAX_FINAL_TILT:g} deg of level and "
        f"{MAX_HEIGHT_ERROR:g} mm of the nominal height. These two thresholds were chosen "
        "after a trial run showed LQR surviving in a crouched, tilted pose.", "",
        f"The force rises in {COARSE} N steps, with {FINE} N steps below the first failure "
        f"of each limit. The search ends {EXTRA * COARSE} N above the first run that does "
        f"not survive, or at {MAX_FORCE} N. \"+\" means no failure was found. Forces in "
        "brackets passed although a smaller push failed.",
        "", table(results), "", "## Limits", "",
        "- These are the largest tested forces that were survived. They are not a "
        "stability proof or a safe limit for the real robot.",
        "- LQR reads the exact body state from the simulator. PD uses joint angles and speeds.",
        "- LQR holds the body at its starting place on the floor. After a strong push the "
        "body returns there while the feet stay where they slid to, so the legs end up "
        "slanted. PD holds the joint angles, so its body stays above its feet.",
        "- The LQR force plan assumes that all four feet are on the ground. After strong "
        "pushes some or all feet lift, so the planned forces are not delivered.",
        "- LQR plans its torques inside the motor limits, so its `saturated` count stays at "
        "zero. Use `max_torque_fraction` in the CSV to see how close it came.",
        "- A run stops as soon as the tilt passes 40 deg, which counts as a fall. PD reaches "
        "more than 39 deg and still recovers at its backward limits, so those limits "
        "depend on this rule.",
        "- Both controllers use their baseline gains.",
        "- The 10 ms delay is an assumption, not a measurement.", "",
        "## Versions", "", *(f"- {name}: {value}" for name, value in data.items()), ""])


def figure(results, plt):
    """Peak tilt against push force, with failures marked."""
    ink, muted, grid = "#191919", "#666666", "#e4e4e4"
    style = {PD: ("#257de0", "o"), LQR: ("#f47230", "s")}
    directions = list(dict.fromkeys(job[1] for job in results))
    fig, axes = plt.subplots(len(DELAYS), len(directions), figsize=(11, 6.2), squeeze=False,
                             sharex=True, sharey=True, layout="constrained")
    tilts = [row["peak_deg"] for rows in results.values() for row in rows.values()
             if survived(row)]
    top = 1.15 * max(tilts)
    for (controller, direction, delay), rows in results.items():
        ax = axes[DELAYS.index(delay)][directions.index(direction)]
        color, marker = style[controller]
        first = limit(rows, standing_again)[1]
        line = [(f, r["peak_deg"]) for f, r in rows.items() if first is None or f < first]
        ax.plot(*zip(*line), color=color, marker=marker, ms=4, lw=2, label=LABELS[controller])
        failed = [f for f, r in rows.items() if not survived(r)]
        # Separate heights keep the two controllers' failure marks apart.
        height = top * (0.97 if controller == PD else 0.90)
        ax.plot(failed, [height] * len(failed), "x", color=color, ms=7, mew=2,
                label=f"{LABELS[controller]} failed")
        poor = [f for f, r in rows.items() if survived(r) and not standing_again(r)]
        ax.plot(poor, [rows[f]["peak_deg"] for f in poor], marker, mfc="white", mec=color,
                ms=5, label=f"{LABELS[controller]} survived, not standing properly")
        above = passed_above(rows, standing_again)
        ax.plot(above, [rows[f]["peak_deg"] for f in above], marker, color=color, ms=4)
        ax.set_title(f"{direction.capitalize()}, {delay} ms delay", loc="left", fontsize=11,
                     color=ink)
        ax.grid(color=grid, lw=0.8)
        ax.spines[["top", "right"]].set_visible(False)
        ax.spines[["bottom", "left"]].set_color(grid)
        ax.tick_params(length=0, colors=muted, labelbottom=True)
        ax.set_ylim(0, 1.03 * top)
    for ax in axes[-1]:
        ax.set_xlabel("Push force [N]", color=muted)
    for row in axes:
        row[0].set_ylabel("Peak tilt [deg]", color=muted)
    # One column per kind of mark, one row per controller.
    handles, names = axes[0][0].get_legend_handles_labels()
    if len(handles) == 6:
        order = (0, 3, 1, 4, 2, 5)
        handles, names = [handles[i] for i in order], [names[i] for i in order]
    fig.legend(handles, names, loc="outside lower center", ncols=3, frameon=False)
    fig.suptitle("Peak tilt against push force, 0.1 s push, no load (simulation)",
                 x=0.01, ha="left", fontsize=13, color=ink)
    return fig


def show_push(controller, direction, force, delay, slow):
    from simulation.lqr_standing import WrenchLQR
    from simulation.push_test import describe, load_model, push

    print(f"\nViewer: {LABELS[controller]}, {direction}, {force} N, {delay} ms delay. "
          "The push comes after 2 s. Close the window to continue.", flush=True)
    result = push(load_model(), controller == PD, direction, float(force), delay=delay / 1000,
                  show=True, slow=slow,
                  controller_factory=WrenchLQR if controller == LQR else None)
    print(describe(result))


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--direction", choices=DIRECTIONS, help="search one direction only")
    parser.add_argument("--no-view", action="store_true")
    parser.add_argument("--slow", type=float, default=4.0, help="viewer slowdown")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    if not math.isfinite(args.slow) or args.slow <= 0:
        parser.error("--slow must be positive")

    directions = (args.direction,) if args.direction else DIRECTIONS
    jobs = [(c, d, delay) for d in directions for delay in DELAYS for c in (PD, LQR)]
    print(f"SIMULATION ONLY | {len(jobs)} searches | push {PUSH:g} s | no load", flush=True)
    results = {}
    with ProcessPoolExecutor(max_workers=WORKERS) as pool:
        for job, rows in pool.map(run_search, jobs):
            results[job] = rows
            controller, direction, delay = job
            print(f"{direction:8} {delay:2} ms  {LABELS[controller]:12} "
                  f"standing again up to {describe_limit(rows, standing_again)} N, "
                  f"survived up to {describe_limit(rows, survived)} N", flush=True)

    if not args.direction:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        args.output.mkdir(parents=True, exist_ok=True)
        save_csv(results, args.output / "push_limit.csv")
        (args.output / "push_limit.md").write_text(report(results), encoding="utf-8")
        fig = figure(results, plt)
        for suffix in ("png", "pdf"):
            fig.savefig(args.output / f"push_limit.{suffix}", dpi=200)
        print(f"Saved push_limit.md, .csv, .png and .pdf in {args.output}")

    if not args.no_view:
        # Show both controllers with the weakest push that makes one of them fall.
        direction, delay = directions[0], DELAYS[-1]
        failures = [limit(results[c, direction, delay])[1] for c in (PD, LQR)]
        if any(failures):
            force = min(filter(None, failures))
            for controller in (PD, LQR):
                show_push(controller, direction, force, delay, args.slow)


if __name__ == "__main__":
    main()
