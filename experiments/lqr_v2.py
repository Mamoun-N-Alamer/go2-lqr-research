"""TEST, not approved: compare LQR version 2 with version 1. Simulation only.

This file can be removed if the team does not approve version 2.

1. Choice: each change alone and combined, at 10 ms delay without load.
2. Push limits: the search of experiment 6 at 0, 10 and 20 ms delay. Only the
   10 ms cases were used for the choice.
3. Sweep: every push from 20 to 600 N in 20 N steps, also with PD, because a
   controller can fail one push and stand up after a stronger one.
4. Heatmap: 60 N pushes in the 90 benchmark cases, to see if anything got worse.

Both versions use the baseline gains.

Run: python -m experiments.lqr_v2          (about 12 minutes, saves every run)
     python -m experiments.lqr_v2 --saved  (uses the saved runs instead)
     python -m experiments.lqr_v2 --show forward --force 220   (viewer: 1, then 2)
"""
import argparse
import math
from concurrent.futures import ProcessPoolExecutor
from itertools import combinations
from pathlib import Path

from experiments.control_effort import DIRECTIONS, LQR, OUTPUT, PAYLOADS, PD
from experiments.gain_tuning import group, load_csv, save_csv
from experiments.push_limit import (
    WORKERS, describe_limit, search, standing_again
)
from experiments.robustness_heatmap import ROWS, figure as heatmap, outcome, recovered
from experiments.tuned_heatmap import ALL_DELAYS
from simulation.lqr_v2 import CHANGES, VERSION_2, lqr2
from simulation.push_test import describe, load_model, push

CONTROLLERS = {"version 1": (), "version 2": VERSION_2}
CHOICES = {" + ".join(c) or "none (version 1)": c
           for n in range(len(CHANGES) + 1) for c in combinations(CHANGES, n)}
LIMIT_DELAYS = (0.0, 10.0, 20.0)  # ms
SWEEP_FORCES = range(20, 601, 20)  # N
CHOICE_DELAY, CHOICE_MAX = 10.0, 400.0
NO_LOAD = (0.0, 0.0)


def run(label, changes, payload, direction, delay, force):
    """One push. `changes` is None for PD with gravity compensation."""
    row = {"controller": label, "payload_kg": payload[0], "payload_x_m": payload[1],
           "direction": direction, "delay_ms": delay, "force_N": float(force)}
    try:
        result = push(load_model(*payload), changes is None, direction, float(force),
                      delay=delay / 1000,
                      controller_factory=None if changes is None else lqr2(changes))
    except (RuntimeError, ValueError, FloatingPointError) as error:
        return row | {"status": "controller_stop", "error": str(error)}
    if result["fell"]:
        status = "fall"
    elif result["rattling"]:
        status = "rattling"
    elif math.isfinite(result["recovery_s"]):
        status = "tilt_recovered"
    else:
        status = "tilt_not_recovered"
    return row | result | {"status": status}


def choice_job(job):
    """20 N steps until the robot does not stand again."""
    label, direction = job
    rows = []
    for force in range(20, int(CHOICE_MAX) + 1, 20):
        rows.append(run(label, CHOICES[label], NO_LOAD, direction, CHOICE_DELAY, force))
        if not standing_again(rows[-1]):
            break
    return rows


def limit_job(job):
    label, direction, delay = job
    return list(search(lambda force: run(label, CONTROLLERS[label], NO_LOAD, direction, delay,
                                         force)).values())


def sweep_job(job):
    label, direction, delay, force = job
    return [run(label, CONTROLLERS.get(label), NO_LOAD, direction, delay, force)]


def heatmap_job(job):
    label, mass, x, direction, delay = job
    return [run(label, CONTROLLERS[label], (mass, x), direction, delay, 60)]


def simulate(only=None):
    """Run all stages, or only the named one, and return the rows."""
    stages = (
        ("choice", choice_job, [(c, d) for c in CHOICES for d in DIRECTIONS]),
        ("limit", limit_job, [(c, d, t) for c in CONTROLLERS for d in DIRECTIONS
                              for t in LIMIT_DELAYS]),
        ("sweep", sweep_job, [(c, d, t, f) for c in (PD, *CONTROLLERS) for d in DIRECTIONS
                              for t in LIMIT_DELAYS for f in SWEEP_FORCES]),
        ("heatmap", heatmap_job, [(c, *r, t) for c in CONTROLLERS for r in ROWS
                                  for t in ALL_DELAYS]))
    saved = []
    with ProcessPoolExecutor(max_workers=WORKERS) as pool:
        for stage, work, jobs in stages:
            if only not in (None, stage):
                continue
            print(f"{stage}: {len(jobs)} jobs", flush=True)
            for rows in pool.map(work, jobs):
                saved += [{"stage": stage} | row for row in rows]
    return saved


def limits_of(rows, *keys):
    """{key values: {force: row}} of the push searches."""
    result = {}
    for row in rows:
        result.setdefault(tuple(row[k] for k in keys), {})[int(row["force_N"])] = row
    return {k: dict(sorted(v.items())) for k, v in result.items()}


def pd_limits():
    """The PD searches of experiment 6 (0 and 10 ms)."""
    rows = [r for r in load_csv(OUTPUT / "push_limit.csv") if r["controller"] == PD]
    return limits_of(rows, "direction", "delay_ms")


def cases(rows, label):
    return {(r["payload_kg"], r["payload_x_m"], r["direction"], r["delay_ms"]): r
            for r in rows if r["controller"] == label}


def paired(rows):
    """Benchmark cases in the layout of robustness_heatmap: version 1 in the first
    panel (PD's place), version 2 in the second."""
    return {(*k, place): row | {"prepush_base_z_m": row.get("prepush_base_z_m", "")}
            for place, label in ((PD, "version 1"), (LQR, "version 2"))
            for k, row in cases(rows, label).items()}


def sweep_counts(rows, direction=None, delay=None):
    """{controller: (runs that stand again, runs)}"""
    result = {}
    for c in (PD, *CONTROLLERS):
        chosen = [r for r in rows if r["controller"] == c and direction in (None, r["direction"])
                  and delay in (None, r["delay_ms"])]
        result[c] = sum(map(standing_again, chosen)), len(chosen)
    return result


def report(saved):
    stages = group(saved, "stage")
    choice = limits_of(stages["choice"], "controller", "direction")
    found = limits_of(stages["limit"], "controller", "direction", "delay_ms")
    pd = pd_limits()
    lines = ["# TEST: LQR version 2 against version 1", "",
             "**Status: test, not approved.** Version 2 is a proposal for review. Version 1 "
             "stays the baseline and does not use any of these files. To remove version 2, "
             "delete `simulation/lqr_v2.py`, `experiments/lqr_v2.py`, `tests/test_lqr_v2.py` "
             "and `experiments/results/noor/lqr_v2*`, and the lines about them in "
             "`experiments/README.md` and `tests/README.md`.", "",
             "Generated by `python -m experiments.lqr_v2`. Simulation only. Both versions use "
             "the baseline gains.", "", "## Changes in version 2", "",
             "- **Contact.** Forces are planned only for the feet on the ground. A lifted leg "
             "returns to its standing joint angles.",
             "- **Relative position.** The horizontal position is measured from the centre of "
             "the feet, not from a fixed place on the floor.", "",
             "## Largest push after which the robot stands again [N]", "",
             "Standing again means within 5 deg of level and 30 mm of the nominal height. No "
             "load, 0.1 s push, 5 N resolution. The search ends at 600 N, and \"+\" means no "
             "failure was found. Forces in brackets passed although a smaller push failed.", "",
             "| Push | Delay [ms] | PD + gravity | LQR version 1 | LQR version 2 |",
             "|---|---|---|---|---|"]
    for direction in DIRECTIONS:
        for delay in LIMIT_DELAYS:
            old = pd.get((direction, delay))
            lines.append(f"| {direction} | {delay:.0f} | "
                         f"{describe_limit(old, standing_again) if old else 'not tested'} | "
                         + " | ".join(describe_limit(found[c, direction, delay], standing_again)
                                      for c in CONTROLLERS) + " |")
    lines += ["", "PD values are from experiment 6. Version 2 was chosen at 10 ms, so 0 and "
              "20 ms are the independent check.", "",
              "At 20 ms the advantage mostly disappears, and the left limit is lower than in "
              "version 1. In both versions most failures at 20 ms come with motors at their "
              "limit. The two changes do not address delay.", "",
              "## Every push from 20 to 600 N", "",
              "Number of pushes, in 20 N steps, after which the robot stands again. A "
              "controller can fail one push and stand up after a stronger one, which the limits "
              "above do not show.", "",
              "| Push | Delay [ms] | PD + gravity | LQR version 1 | LQR version 2 |",
              "|---|---|---|---|---|"]
    for direction in (*DIRECTIONS, None):
        for delay in LIMIT_DELAYS:
            counts = sweep_counts(stages["sweep"], direction, delay)
            lines.append(f"| {direction or 'all'} | {delay:.0f} | "
                         + " | ".join(f"{a} of {b}" for a, b in counts.values()) + " |")
    lines += ["", "## How the changes were chosen", "",
              f"Largest push after which the robot stands again at {CHOICE_DELAY:.0f} ms delay, "
              f"in 20 N steps up to {CHOICE_MAX:.0f} N.", "",
              "| Changes | Left | Forward | Backward |", "|---|---|---|---|"]
    for label, changes in CHOICES.items():
        values = [describe_limit(choice[label, d], standing_again) for d in DIRECTIONS]
        lines.append(f"| {label}{' (version 2)' if changes == VERSION_2 else ''} | "
                     + " | ".join(values) + " |")
    grid = paired(stages["heatmap"])
    lines += ["", "\"Vertical\" keeps the planned vertical force close to the requested one.", "",
              "## 60 N pushes in the 90 benchmark cases (relative tilt, not absolute posture)", "",
              "| | Version 1 | Version 2 |", "|---|---|---|"]
    for text, choose in [("Tilt recovered", {})] + [
            (f"Tilt recovered, {name}", {"payload": p}) for p, name in PAYLOADS.items()]:
        lines.append(f"| {text} | " + " | ".join(
            "{} of {}".format(*recovered(grid, place, **choose)) for place in (PD, LQR)) + " |")
    first, second = (cases(stages["heatmap"], c) for c in CONTROLLERS)
    both = [k for k in first if all(outcome(grid[(*k, place)]) == "tilt_recovered"
                                    for place in (PD, LQR))]
    for text, key, digits in (("Mean peak tilt [deg]", "peak_deg", 2),
                              ("Mean body shift [mm]", "body_shift_mm", 1),
                              ("Mean effort [(N m)^2 s]", "effort", 0)):
        means = [sum(c[k][key] for k in both) / len(both) for c in (first, second)]
        lines.append(f"| {text} | {means[0]:.{digits}f} | {means[1]:.{digits}f} |")
    heights = [[abs(c[k]["final_height_error_mm"]) for k in both if k[0] > 0]
               for c in (first, second)]
    lines.append("| Mean height error with 5 kg, size [mm] | "
                 + " | ".join(f"{sum(h) / len(h):.1f}" for h in heights) + " |")
    stops = [r for r in saved if r["status"] == "controller_stop"
             and r["controller"] in ("version 2", " + ".join(VERSION_2))]
    stop_counts = {stage: sum(r["stage"] == stage for r in stops) for stage in stages}
    stop_detail = ", ".join(f"{n} {stage}" for stage, n in sorted(stop_counts.items()) if n) or "none"
    lines += ["", f"The means use the {len(both)} cases in which both versions recovered.", "",
              "## Limits", "",
              f"- Version 2 recorded {len(stops)} controller-stop trial rows across all stages "
              f"({stop_detail}); repeated conditions may occur in different stages. A solver "
              "stop does not establish that the force QP is infeasible. These runs count as "
              "failures. A real controller would need a validated fallback.",
              "- Standing again is an endpoint posture criterion, not planted standing or "
              "a slip/flight bound. Contact-loss duration means fewer than four foot contacts; "
              "it cannot be interpreted as airborne duration.",
              "- Version 2 does not return to its starting place. After a slide it stands where "
              "its feet stopped.",
              "- Version 2 does not take steps.",
              "- Version 2 reads from the simulator which feet touch the ground. The real robot "
              "would need its foot sensors for this, and they can be wrong or late.",
              "- Both versions read the exact body state from the simulator. PD uses joint "
              "angles and speeds.",
              "- The gains for a lifted leg (30 N m/rad, 1 N m s/rad) are first values, not tuned.",
              "- Floor friction is 0.4 and flat. A foot that catches on an edge would behave "
              "differently.", "", "## Versions", "",
              *(f"- {k}: {', '.join(sorted({str(r[k]) for r in saved if r.get(k) not in (None, '')})) or 'not recorded'}"
                for k in ("commit", "unitree_mujoco_commit", "mujoco_version", "numpy_version", "scipy_version")), ""]
    return "\n".join(lines)


def figure(saved, plt):
    """Every push of the sweep: filled if the robot stands again, hollow if not."""
    ink, muted, grid = "#191919", "#666666", "#e4e4e4"
    series = ((PD, "PD + gravity", "#257de0"), ("version 1", "LQR version 1", "#f47230"),
              ("version 2", "LQR version 2", "#00b894"))
    rows = group(saved, "stage")["sweep"]
    fig, axes = plt.subplots(1, 3, figsize=(13, 5), sharey=True, layout="constrained")
    for ax, direction in zip(axes, DIRECTIONS):
        ticks = []
        for j, delay in enumerate(LIMIT_DELAYS):
            for i, (controller, label, color) in enumerate(series):
                y = 4 * j + i
                ticks.append((y, f"{label}, {delay:.0f} ms"))
                chosen = [r for r in rows if (r["controller"], r["direction"], r["delay_ms"])
                          == (controller, direction, delay)]
                good = [r["force_N"] for r in chosen if standing_again(r)]
                bad = [r["force_N"] for r in chosen if not standing_again(r)]
                ax.plot(good, [y] * len(good), "s", color=color, ms=6.5)
                ax.plot(bad, [y] * len(bad), "x", color="#b0b0b0", ms=4, mew=1)
        ax.set_title(f"{direction.capitalize()} push", loc="left", fontsize=11, color=ink)
        ax.set_yticks(*zip(*ticks))
        ax.set_xlabel("Push force [N]", color=muted)
        ax.set_xlim(0, 620)
        ax.grid(axis="x", color=grid, lw=0.8)
        ax.set_axisbelow(True)
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.spines["bottom"].set_color(grid)
        ax.tick_params(length=0, colors=muted)
    axes[0].tick_params(axis="y", colors=ink)
    axes[0].invert_yaxis()
    fig.suptitle("Square: the robot stands again. Cross: it does not. "
                 "0.1 s push, no load (simulation)", x=0.01, ha="left", fontsize=12, color=ink)
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--saved", action="store_true", help="use the saved runs")
    parser.add_argument("--show", choices=DIRECTIONS, help="show both versions in the viewer")
    parser.add_argument("--force", type=float, default=220.0, help="push for --show, in N")
    parser.add_argument("--delay-ms", type=float, default=10.0, help="delay for --show")
    parser.add_argument("--slow", type=float, default=4.0, help="viewer slowdown")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    if args.show:
        for label, changes in CONTROLLERS.items():
            print(f"\nViewer: LQR {label}, {args.show}, {args.force:g} N, {args.delay_ms:g} ms "
                  "delay. The push comes after 2 s. Close the window to continue.", flush=True)
            print(describe(push(load_model(), False, args.show, args.force,
                                delay=args.delay_ms / 1000, show=True, slow=args.slow,
                                controller_factory=lqr2(changes))))
        return

    args.output.mkdir(parents=True, exist_ok=True)
    path = args.output / "lqr_v2.csv"
    if not args.saved:
        save_csv(simulate(), path)
    elif not path.exists():
        parser.error(f"no saved runs in {path}")
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    saved = load_csv(path)
    text = report(saved)
    (args.output / "lqr_v2.md").write_text(text, encoding="utf-8")
    grid = paired(group(saved, "stage")["heatmap"])
    for name, fig in (("lqr_v2", figure(saved, plt)),
                      ("lqr_v2_heatmap", heatmap(grid, plt, ALL_DELAYS, labels={
                          PD: "LQR version 1", LQR: "LQR version 2"}))):
        for suffix in ("png", "pdf"):
            fig.savefig(args.output / f"{name}.{suffix}", dpi=200)
    print(text.split("## Largest")[1].split("## Limits")[0])
    print(f"Saved lqr_v2.md, .csv and the figures in {args.output}")


if __name__ == "__main__":
    main()
