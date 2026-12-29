"""Plot the traces of matched_dlqr_failure_study.

Run: python -m experiments.plot_matched_dlqr_failures results/failure_study --figures results/figures
matlab/matched_dlqr_failure_plots.m draws the same figures from the same files.
"""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from experiments.matched_dlqr_failure_study import CASE_NAMES, CASES, CONTROLLERS, PUSH

INK, MUTED, GRID = "#191919", "#666666", "#e4e4e4"
NAMES = {"v3": "V3 LQR", "body-pd": "Body PD", "tuned-dlqr": "Tuned DLQR"}
COLORS = {"v3": "#f47230", "body-pd": "#257de0", "tuned-dlqr": "#00b894"}
TITLES = {"fresh_backward_310N": "310 N backward, 20 ms delay",
          "fresh_right_180N": "180 N right, 14 ms delay",
          "fresh_rear_low_mu": "105 N backward, 26 ms delay, 5 kg at the rear, friction 0.28"}
WINDOW = (-0.1, 1.5)  # s from the start of the push


def load(folder, case, controller):
    with (folder / f"{case}__{controller}.csv").open(encoding="utf-8") as file:
        rows = [r for r in csv.DictReader(file) if WINDOW[0] <= float(r["time_s"]) <= WINDOW[1]]
    return {k: np.array([float(r[k] or "nan") for r in rows]) for k in rows[0]}


def panels(direction):
    """Rows of the detail figure: axis label and lines (column, label, colour, style, scale)."""
    side = direction in ("left", "right")
    axis, moment = ("y", "mx") if side else ("x", "my")
    pairs = ((("FR", "RR"), "right"), (("FL", "RL"), "left")) if side else (
        (("FR", "FL"), "front"), (("RR", "RL"), "rear"))
    blue, orange = COLORS["body-pd"], COLORS["v3"]
    return [
        ("Tilt [deg]", [("relative_roll_deg", "roll", blue, "-", 1),
                        ("relative_pitch_deg", "pitch", orange, "-", 1)]),
        ("Height error [mm]", [("height_error_mm", None, INK, "-", 1)]),
        (f"Body velocity {axis} [m/s]", [(f"body_v{axis}_m_s", None, INK, "-", 1)]),
        ("Base margin [mm]", [("base_margin_mm", None, INK, "-", 1)]),
        ("Foot force [N]", [(feet, f"{name} feet", color, "-", 1)
                            for (feet, name), color in zip(pairs, (blue, orange))]),
        ("Feet touching", [("contacts", None, INK, "-", 1)]),
        (f"Moment {moment} [N m]", [(f"desired_{moment}", "desired", MUTED, "--", 1),
                                    (f"planned_{moment}", "planned", INK, "-", 1)]),
        (f"Force f{axis} [N]", [(f"desired_f{axis}", "desired", MUTED, "--", 1),
                                (f"planned_f{axis}", "planned", INK, "-", 1)]),
        ("Largest motor use [%]", [("requested_max_torque_fraction", "requested", MUTED, "--", 100),
                                   ("applied_max_torque_fraction", "applied", INK, "-", 100)]),
    ]


def series(data, column):
    if isinstance(column, tuple):
        return sum(data[f"{foot}_normal_contact_N"] for foot in column)
    return data[column]


def style(ax):
    ax.axvspan(0, PUSH, color="#eeeeee", zorder=0)
    ax.grid(color=GRID, lw=0.6)
    ax.set_axisbelow(True)
    ax.spines[["top", "right"]].set_visible(False)
    ax.spines[["left", "bottom"]].set_color(MUTED)
    ax.tick_params(colors=MUTED, labelsize=8)
    ax.set_xlim(WINDOW)


def detail(folder, case):
    runs = [(k, load(folder, case, label)) for k, label in CONTROLLERS.items()]
    rows = panels(CASES[case].direction)
    fig, axes = plt.subplots(len(rows), 3, figsize=(11, 15), sharex=True, sharey="row",
                             layout="constrained")
    for column, (key, data) in enumerate(runs):
        end = data["time_s"][-1]
        fell = end < WINDOW[1] - 0.01
        for row, (label, lines) in enumerate(rows):
            ax = axes[row, column]
            style(ax)
            for name, text, color, dash, scale in lines:
                ax.plot(data["time_s"], scale * series(data, name), dash, color=color, lw=1.4,
                        label=text)
            if fell:
                ax.axvline(end, color="#c0392b", lw=1.2)
            if column == 0:
                ax.set_ylabel(label, fontsize=8.5, color=INK)
                if lines[0][1]:
                    ax.legend(fontsize=7.5, frameon=False, loc="lower right", ncols=2,
                              bbox_to_anchor=(1.02, 0.94), borderaxespad=0)
        axes[0, column].set_title(
            NAMES[key] + (f": fell at {end:.2f} s" if fell else ": stood again"),
            fontsize=10.5, color=INK, loc="left")
        axes[3, column].axhline(0, color="#c0392b", lw=0.8, ls=":")
        axes[-1, column].set_xlabel("Time from the start of the push [s]", fontsize=8.5, color=INK)
    axes[7, 0].set_ylim(-150, 400)
    fig.suptitle(TITLES[case] + "\nGrey band: push. Red line: fall.", fontsize=12, color=INK,
                 x=0.01, ha="left")
    return fig


def overview(folder):
    fig, axes = plt.subplots(2, 3, figsize=(12, 6), sharex=True, layout="constrained")
    for column, case in enumerate(CASE_NAMES):
        side = CASES[case].direction in ("left", "right")
        tilt = "relative_roll_deg" if side else "relative_pitch_deg"
        for row, name in enumerate((tilt, "base_margin_mm")):
            ax = axes[row, column]
            style(ax)
            for key, label in CONTROLLERS.items():
                data = load(folder, case, label)
                ax.plot(data["time_s"], data[name], color=COLORS[key], lw=1.8, label=NAMES[key])
                if data["time_s"][-1] < WINDOW[1] - 0.01:
                    if row == 0 and abs(data[name][-1]) < 30:
                        ax.annotate("fell sideways", (data["time_s"][-1], data[name][-1]),
                                    xytext=(0, 9), textcoords="offset points", ha="center",
                                    fontsize=8.5, color=INK)
                    ax.plot(data["time_s"][-1], data[name][-1], "x", color=COLORS[key], ms=8, mew=2)
        axes[0, column].set_title(TITLES[case].replace(", 5 kg", ",\n5 kg"), fontsize=10,
                                  color=INK, loc="left")
        axes[0, column].set_ylabel(("Roll" if side else "Pitch") + " [deg]", fontsize=9, color=INK)
        axes[1, column].axhline(0, color="#c0392b", lw=1, ls=":")
        axes[1, column].set_xlabel("Time from the start of the push [s]", fontsize=9, color=INK)
    axes[1, 0].set_ylabel("Base margin [mm]", fontsize=9, color=INK)
    axes[0, 0].legend(fontsize=9, frameon=False, loc="lower left")
    fig.suptitle("Three cases with the archived gains. Grey band: push. Cross: fall.\n"
                 "Base margin: distance from the base to the feet on the pushed side. "
                 "Below zero, the base is past them.", fontsize=11, color=INK, x=0.01, ha="left")
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("run", type=Path, help="folder written by matched_dlqr_failure_study")
    parser.add_argument("--figures", type=Path, required=True)
    args = parser.parse_args()
    args.figures.mkdir(parents=True, exist_ok=True)
    figures = {"overview": overview(args.run), **{c: detail(args.run, c) for c in CASE_NAMES}}
    for name, fig in figures.items():
        for suffix in ("png", "pdf"):
            fig.savefig(args.figures / f"{name}.{suffix}", dpi=150)


if __name__ == "__main__":
    main()
