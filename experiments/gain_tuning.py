"""Tune the PD and LQR gains with one rule, then check them on unseen cases.

Simulation only. The baseline controllers are not changed.

Rule, fixed before the first run and the same for both controllers:
  1. Keep the settings that recover in the most tuning cases: 60 N pushes to the
     left, forward and backward, at 10 and 20 ms delay, without load.
  2. For these, raise the push in 20 N steps at 10 ms delay. The limit is the last
     force after which the robot stands again in all three directions.
  3. Among settings within 20 N of the best limit, take the lowest mean peak tilt
     over the tuning cases.

PD tries every pair of Kp and Kd on a grid. LQR changes one weight at a time.
The baseline and the chosen setting are then compared on cases that the rule
never used: 5 kg loads, other delays, and push limits without delay.

Run: python -m experiments.gain_tuning          (about 6 minutes, saves every run)
     python -m experiments.gain_tuning --saved  (uses the saved runs instead)
Add --no-view to skip the viewer.
"""
import argparse
import csv
import math
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from controllers.wrench_lqr import STATE_SCALE, WRENCH_SCALE, discrete_lqr
from experiments.control_effort import DIRECTIONS, LABELS, LQR, OUTPUT, PAYLOADS, PD
from experiments.push_limit import WORKERS, metadata, standing_again
from models.standing_model import standing_model
from simulation.lqr_standing import WrenchLQR
from simulation.push_test import DT, KD, KP, describe, load_model, push

KP_VALUES = (40.0, 60.0, 80.0, 100.0)  # N m/rad
KD_VALUES = (1.0, 2.0, 3.0, 4.0)       # N m s/rad
# LQR scale: a deviation of this size costs 1, so a larger scale means a lower cost.
WEIGHTS = {"horizontal position": ("state", [0, 1]), "height": ("state", [2]),
           "roll and pitch": ("state", [3, 4]), "yaw": ("state", [5]),
           "velocity": ("state", [6, 7, 8]), "angular velocity": ("state", [9, 10, 11]),
           "force": ("input", [0, 1, 2]), "moment": ("input", [3, 4, 5])}
FACTORS = (0.25, 0.5, 2.0, 4.0)

FORCE, STEP, MAX_FORCE = 60.0, 20.0, 400.0  # N
NO_LOAD = (0.0, 0.0)
TUNING = [(NO_LOAD, d, delay) for delay in (10.0, 20.0) for d in DIRECTIONS]
UNSEEN = ([(NO_LOAD, d, delay) for delay in (16.0, 24.0) for d in DIRECTIONS]
          + [(p, d, delay) for p in PAYLOADS if p != NO_LOAD
             for delay in (10.0, 16.0, 20.0, 24.0) for d in DIRECTIONS])

BASELINE = {PD: (KP, KD), LQR: ("baseline", 1.0)}
SETTINGS = {PD: [(kp, kd) for kp in KP_VALUES for kd in KD_VALUES],
            LQR: [BASELINE[LQR]] + [(w, f) for w in WEIGHTS for f in FACTORS]}


def lqr_scales(setting):
    """(state scale, input scale) of an LQR setting (weight name, factor)."""
    scales = {"state": STATE_SCALE.copy(), "input": WRENCH_SCALE.copy()}
    name, factor = setting
    if name != "baseline":
        kind, index = WEIGHTS[name]
        scales[kind][index] *= factor
    return scales["state"], scales["input"]


def lqr_factory(setting):
    """The baseline LQR with another gain. The force plan stays the same."""
    def build(model, data):
        controller = WrenchLQR(model, data)
        system = standing_model("wrench", "planted").discretize(DT)
        controller.K = discrete_lqr(system.A, system.B, *lqr_scales(setting))
        controller.radius = np.max(np.abs(np.linalg.eigvals(
            system.A - system.B @ controller.K)))
        return controller
    return build


def options(controller, setting):
    if controller == PD:
        return {"gravity": True, "kp": setting[0], "kd": setting[1]}
    return {"gravity": False, "controller_factory": lqr_factory(setting)}


def run(controller, setting, payload, direction, delay, force=FORCE):
    row = {"controller": controller, "setting": name(controller, setting),
           "payload_kg": payload[0], "payload_x_m": payload[1], "direction": direction,
           "delay_ms": delay, "force_N": force}
    try:
        result = push(load_model(*payload), direction=direction, force=force,
                      delay=delay / 1000, **options(controller, setting))
    except (RuntimeError, ValueError, FloatingPointError) as error:
        return row | {"status": "controller_stop", "error": str(error)}
    if result["fell"]:
        status = "fall"
    elif not result["completed"]:
        status = "incomplete"
    elif result["rattling"]:
        status = "rattling"
    elif math.isfinite(result["recovery_s"]):
        status = "tilt_recovered"
    else:
        status = "tilt_not_recovered"
    return row | result | {"status": status}


def name(controller, setting):
    if controller == PD:
        return f"Kp={setting[0]:g}, Kd={setting[1]:g}"
    return "baseline" if setting[0] == "baseline" else f"{setting[0]} scale x{setting[1]:g}"


def recovered(rows):
    return sum(row["status"] == "tilt_recovered" for row in rows)


def mean(rows, key):
    return float(np.mean([row[key] for row in rows]))


def stayed_up(row):
    return row["status"] in ("tilt_recovered", "tilt_not_recovered")


def tuning_job(job):
    return [run(*job, *case) for case in TUNING]


def unseen_job(job):
    controller, setting, case = job
    return run(controller, setting, *case)


def limit_job(job):
    """Raise the push until the robot does not stand again in every direction."""
    controller, setting, directions, delay = job
    rows, force = [], FORCE
    while force <= MAX_FORCE:
        for direction in directions:
            rows.append(run(controller, setting, NO_LOAD, direction, delay, force))
            if not standing_again(rows[-1]):
                return rows
        force += STEP
    return rows


def limit_of(rows):
    """Largest force in N that passed, from the rows of limit_job."""
    last = rows[-1]
    return last["force_N"] if standing_again(last) else last["force_N"] - STEP


def finalists(tuning):
    """Step 1 of the rule. tuning: {setting: rows of the tuning cases}."""
    most = max(map(recovered, tuning.values()))
    return [s for s, rows in tuning.items() if recovered(rows) == most]


def choose(tuning, limits):
    """Step 3 of the rule. limits: {setting: limit} of the finalists."""
    best = max(limits.values())
    return min((s for s, value in limits.items() if value >= best - STEP),
               key=lambda s: mean(tuning[s], "peak_deg"))


def group(rows, key):
    groups = {}
    for row in rows:
        groups.setdefault(row[key], []).append(row)
    return groups


def analyse(saved):
    """Apply the rule to the saved rows. Settings are identified by their names."""
    data = {}
    for c in (PD, LQR):
        stages = group([row for row in saved if row["controller"] == c], "stage")
        tuning = group(stages["tuning"], "setting")
        limits = {s: limit_of(rows) for s, rows in group(stages["limit_10ms"], "setting").items()}
        zero = {s: {d: limit_of(rows) for d, rows in group(part, "direction").items()}
                for s, part in group(stages["limit_0ms"], "setting").items()}
        data[c] = {"tuning": tuning, "limits": limits, "chosen": choose(tuning, limits),
                   "unseen": group(stages["unseen"], "setting"), "zero": zero}
    return data


def comparison(data, controller):
    """Metrics of the baseline and the chosen setting on the unseen cases."""
    unseen = data[controller]["unseen"]
    both = [i for i in range(len(UNSEEN)) if all(stayed_up(rows[i]) for rows in unseen.values())]
    result = {}
    for setting, rows in unseen.items():
        shared = [rows[i] for i in both]
        loaded = [r for r in shared if r["payload_kg"] > 0]
        rear = [r for r in loaded if r["payload_x_m"] < 0]
        result[setting] = {
            "recovered": recovered(rows), "fell": sum(r["status"] == "fall" for r in rows),
            "peak_deg": mean(shared, "peak_deg"), "effort": mean(shared, "effort"),
            "height_mm": mean(loaded, "final_height_error_mm"),
            "pitch_deg": mean(rear, "final_pitch_deg"), "zero": data[controller]["zero"][setting]}
    return result


def label(controller, setting):
    baseline = setting == name(controller, BASELINE[controller])
    return setting + (" (baseline)" if baseline and controller == PD else "")


def at_edge(controller, setting):
    """True if a value of the chosen setting is the smallest or largest one tried."""
    values = next(s for s in SETTINGS[controller] if name(controller, s) == setting)
    if values == BASELINE[controller]:
        return False
    if controller == PD:
        return values[0] in (KP_VALUES[0], KP_VALUES[-1]) or values[1] in (KD_VALUES[0],
                                                                           KD_VALUES[-1])
    return values[1] in (FACTORS[0], FACTORS[-1])


def report(data):
    lines = ["# Experiment 7: gain tuning", "",
             "Generated by `python -m experiments.gain_tuning`. Simulation only. "
             "The baseline controllers are not changed.", "", "## Rule", "",
             "The rule was fixed before the first run and is the same for both controllers.", "",
             "1. Keep the settings that recover in the most tuning cases: 60 N pushes in three "
             "directions, at 10 and 20 ms delay, without load.",
             "2. Raise the push in 20 N steps at 10 ms delay. The limit is the last force after "
             "which the robot stands again in all three directions.",
             "3. Among settings within 20 N of the best limit, take the lowest mean peak tilt "
             "over the tuning cases.", "",
             "PD tries every pair on the grid. LQR changes one weight at a time. A larger LQR "
             "scale means a lower cost.", "", "## Check on unseen cases", "",
             f"{len(UNSEEN)} cases with a 60 N push: no load at 16 and 24 ms, and 5 kg loads at "
             "10, 16, 20 and 24 ms. The rule did not use them. Tilt, height, pitch and effort are "
             "means over the cases in which the baseline and the chosen setting both stayed up.",
             "", "| Controller | Setting | Recovered | Fell | Peak tilt [deg] "
             "| Height error with 5 kg [mm] | Final pitch with rear load [deg] "
             "| Effort [(N m)^2 s] | Limit left / forward / backward, 0 ms [N] |",
             "|" + "---|" * 9]
    for c in (PD, LQR):
        for setting, m in comparison(data, c).items():
            lines.append(
                f"| {LABELS[c]} | {label(c, setting)} | {m['recovered']} of {len(UNSEEN)} "
                f"| {m['fell']} | {m['peak_deg']:.2f} | {m['height_mm']:.1f} "
                f"| {m['pitch_deg']:.1f} | {m['effort']:.0f} | "
                + " / ".join(f"{m['zero'][d]:.0f}" for d in DIRECTIONS) + " |")
    lines.append("")
    for c in (PD, LQR):
        lines += [f"## {LABELS[c]}: all settings", "",
                  "| Setting | Recovered | Limit, 10 ms [N] | Mean peak tilt [deg] | "
                  "Mean effort [(N m)^2 s] |", "|---|---|---|---|---|"]
        for setting, rows in data[c]["tuning"].items():
            chosen = " (chosen)" if setting == data[c]["chosen"] else ""
            limits = data[c]["limits"]
            value = f"{limits[setting]:.0f}" if setting in limits else "-"
            metrics = (f"{mean(rows, 'peak_deg'):.2f} | {mean(rows, 'effort'):.0f}"
                       if all(map(stayed_up, rows)) else "- | -")
            lines.append(f"| {label(c, setting)}{chosen} | {recovered(rows)} of {len(rows)} "
                         f"| {value} | {metrics} |")
        lines.append("")
    lines += ["A dash means the setting failed step 1, or that a fall cut the metrics short.", "",
              "## Limits", ""]
    lines += [f"- The chosen {LABELS[c]} setting is at the edge of the tested range, so a value "
              "outside the range may be better." for c in (PD, LQR)
              if at_edge(c, data[c]["chosen"])]
    lines += ["- PD had 16 settings on a grid of pairs. LQR had 33 settings, but only one "
              "weight changed at a time, so pairs of weights were not tried.",
              "- The limits use 20 N steps, so a difference of one step may not matter.",
              "- LQR reads the exact body state from the simulator. PD uses joint angles and "
              "speeds.",
              "- The delays are assumptions, not measurements.",
              "- An earlier quick test had already shown that a looser horizontal position "
              "changes the LQR push limit.", "",
              "## Versions", "", *(f"- {k}: {v}" for k, v in metadata().items()), ""]
    return "\n".join(lines)


def figure(data, plt):
    """Baseline and chosen setting of each controller on the unseen cases."""
    ink, muted, grid = "#191919", "#666666", "#e4e4e4"
    color = {PD: "#257de0", LQR: "#f47230"}
    rows = [(c, s, m) for c in (PD, LQR) for s, m in comparison(data, c).items()]
    panels = ((f"Recovered, of {len(UNSEEN)} unseen cases", lambda m: m["recovered"], "{:.0f}"),
              ("Mean peak tilt [deg]", lambda m: m["peak_deg"], "{:.2f}"),
              ("Height error with 5 kg, size [mm]", lambda m: abs(m["height_mm"]), "{:.0f}"),
              ("Weakest push limit, 0 ms delay [N]", lambda m: min(m["zero"].values()), "{:.0f}"))
    fig, axes = plt.subplots(1, 4, figsize=(13, 3.6), sharey=True, layout="constrained")
    for ax, (title, value, form) in zip(axes, panels):
        for y, (c, setting, m) in enumerate(rows):
            tuned = setting != name(c, BASELINE[c])
            ax.barh(y, value(m), height=0.55, color=color[c], alpha=1.0 if tuned else 0.45)
            ax.annotate(form.format(value(m)), (value(m), y), xytext=(5, 0),
                        textcoords="offset points", va="center", fontsize=9, color=ink)
        ax.set_title(title, loc="left", fontsize=10, color=ink)
        ax.set_xlim(0, 1.18 * max(value(m) for *_, m in rows))
        ax.grid(axis="x", color=grid, lw=0.8)
        ax.set_axisbelow(True)
        ax.spines[["top", "right", "left"]].set_visible(False)
        ax.spines["bottom"].set_color(grid)
        ax.tick_params(length=0, colors=muted)
    axes[0].set_yticks(range(len(rows)), [
        f"{LABELS[c]}, " + ("baseline" if s == name(c, BASELINE[c]) else f"tuned\n{s}")
        for c, s, _ in rows])
    axes[0].tick_params(axis="y", colors=ink)
    axes[0].invert_yaxis()
    fig.suptitle("Baseline and tuned gains, 60 N push on cases not used for tuning (simulation)",
                 x=0.01, ha="left", fontsize=12, color=ink)
    return fig


def load_csv(path):
    def convert(text):
        try:
            return float(text)
        except ValueError:
            return text

    with open(path, newline="", encoding="utf-8") as file:
        return [{k: convert(v) for k, v in row.items()} for row in csv.DictReader(file)]


def save_csv(rows, path):
    extra = metadata()
    fields = list(dict.fromkeys(key for row in rows for key in row | extra))
    with open(path, "w", newline="", encoding="utf-8") as file:
        writer = csv.DictWriter(file, fieldnames=fields)
        writer.writeheader()
        writer.writerows(row | extra for row in rows)


def simulate():
    """Run every stage and return all rows."""
    print("SIMULATION ONLY | tuning on 6 cases without load, about 6 minutes", flush=True)
    saved = []

    def keep(stage, groups):
        saved.extend({"stage": stage} | row for rows in groups for row in rows)

    with ProcessPoolExecutor(max_workers=WORKERS) as pool:
        for c in (PD, LQR):
            by_name = {name(c, s): s for s in SETTINGS[c]}
            rows = list(pool.map(tuning_job, [(c, s) for s in SETTINGS[c]]))
            keep("tuning", rows)
            tuning = dict(zip(by_name, rows))
            kept = finalists(tuning)
            print(f"{LABELS[c]}: {len(kept)} of {len(by_name)} settings pass step 1 with "
                  f"{recovered(tuning[kept[0]])} of {len(TUNING)} cases", flush=True)
            rows = list(pool.map(limit_job, [(c, by_name[s], DIRECTIONS, 10.0) for s in kept]))
            keep("limit_10ms", rows)
            chosen = choose(tuning, dict(zip(kept, map(limit_of, rows))))
            print(f"{LABELS[c]}: chosen {chosen}", flush=True)
            settings = list(dict.fromkeys((BASELINE[c], by_name[chosen])))
            keep("unseen", [list(pool.map(
                unseen_job, [(c, s, case) for s in settings for case in UNSEEN]))])
            keep("limit_0ms", pool.map(
                limit_job, [(c, s, (d,), 0.0) for s in settings for d in DIRECTIONS]))
    return saved


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--saved", action="store_true", help="use the saved runs")
    parser.add_argument("--no-view", action="store_true")
    parser.add_argument("--output", type=Path, default=OUTPUT)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    path = args.output / "gain_tuning.csv"
    if not args.saved:
        save_csv(simulate(), path)
    elif not path.exists():
        parser.error(f"no saved runs in {path}")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    data = analyse(load_csv(path))
    (args.output / "gain_tuning.md").write_text(report(data), encoding="utf-8")
    fig = figure(data, plt)
    for suffix in ("png", "pdf"):
        fig.savefig(args.output / f"gain_tuning.{suffix}", dpi=200)
    for c in (PD, LQR):
        for setting, m in comparison(data, c).items():
            print(f"{LABELS[c]}, {label(c, setting)}: {m['recovered']} of {len(UNSEEN)} unseen "
                  f"cases recovered, {m['fell']} fell")
    print(f"Saved gain_tuning.md, .csv, .png and .pdf in {args.output}")
    if args.no_view:
        return
    for c in (PD, LQR):
        for s in SETTINGS[c]:
            if name(c, s) not in data[c]["unseen"]:
                continue
            print(f"\nViewer: {LABELS[c]}, {name(c, s)}, {FORCE:g} N to the left, 20 ms delay, "
                  "4x slow motion. Close the window to continue.", flush=True)
            print(describe(push(load_model(), direction="left", force=FORCE, delay=0.020,
                                show=True, slow=4, **options(c, s))))


if __name__ == "__main__":
    main()
