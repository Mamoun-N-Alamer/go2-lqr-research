"""Plot step 2 of the integral action study.

Run: python -m experiments.plot_integral_action results/integral_action
"""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

from experiments.integral_action_study import (BEYOND, GROUPS, LOAD_HEIGHT_MM, LOAD_TILT_DEG,
                                               LOADS, PUSHES, push_cases)

INK, MUTED, GRID = "#191919", "#666666", "#e4e4e4"
WITHOUT, WITH = "#f47230", "#257de0"
BASES = {"v3": ("V3 LQR", "V3 + integral"), "body-pd": ("Body PD", "Body PID")}
LOAD_LABELS = {"load_none": "no load", "load_3kg": "3 kg centre", "load_7kg": "7 kg centre",
               "load_9kg": "9 kg centre", "load_5kg_front": "5 kg front",
               "load_9kg_front": "9 kg front", "load_7kg_rear": "7 kg rear",
               "load_9kg_rear": "9 kg rear"}
GROUP_LABELS = {"left": "Left, no load, 8 ms", "right_4kg": "Right, 4 kg, 16 ms",
                "forward": "Forward, no load, 12 ms", "backward": "Backward, no load, 12 ms",
                "forward_6kg": "Forward, 6 kg front, 20 ms",
                "backward_6kg_low_mu": "Backward, 6 kg rear, 20 ms, friction 0.34"}


def load(path):
    with path.open(encoding="utf-8") as file:
        return {(r["name"], r["controller"], r["ti_s"] != ""): r for r in csv.DictReader(file)}


def style(ax):
    ax.spines[["top", "right"]].set_visible(False)
    ax.spines[["left", "bottom"]].set_color(MUTED)
    ax.tick_params(colors=MUTED, labelsize=8.5)
    ax.set_axisbelow(True)


def load_figure(rows):
    fig, axes = plt.subplots(2, 2, figsize=(10.5, 6.5), sharey=True, sharex="col",
                             layout="constrained")
    measures = (("Final height error [mm]", LOAD_HEIGHT_MM,
                 lambda r: abs(float(r["final_height_error_mm"]))),
                ("Final tilt, larger of roll and pitch [deg]", LOAD_TILT_DEG,
                 lambda r: max(abs(float(r["final_roll_deg"])), abs(float(r["final_pitch_deg"])))))
    for i, (base, names) in enumerate(BASES.items()):
        for j, (label, limit, value) in enumerate(measures):
            ax = axes[i, j]
            style(ax)
            ax.grid(axis="x", color=GRID, lw=0.6)
            for y, case in enumerate(LOADS):
                pair = [rows[case.name, base, k] for k in (False, True)]
                points = [value(r) if r["status"] != "controller_stop" else None for r in pair]
                if None not in points:
                    ax.plot(points, [y, y], color="#bdbdbd", lw=2, zorder=1)
                for x, r, color, name in zip(points, pair, (WITHOUT, WITH), names):
                    if x is not None:
                        ax.scatter(x, y, s=55, color=color, label=name if y == 0 else None, zorder=2,
                                   marker="o" if r["standing_again"] == "True" else "X")
            ax.axvline(limit, color=MUTED, lw=1, ls=":")
            ax.set_yticks(range(len(LOADS)), [LOAD_LABELS[c.name] for c in LOADS])
            if i == 1:
                ax.set_xlabel(label, color=INK, fontsize=9.5)
            if j == 0:
                ax.legend(frameon=False, fontsize=9, loc="upper right")
        axes[i, 0].set_title(names[0], loc="left", fontsize=11, color=INK)
    axes[0, 0].invert_yaxis()
    fig.suptitle("Loads without a push. Dotted line: success limit. X: did not stand.",
                 x=0.01, ha="left", fontsize=11.5, color=INK)
    return fig


def push_figure(rows, beyond=None):
    fig, axes = plt.subplots(3, 2, figsize=(11, 7.5), layout="constrained")
    lines = [(base, k, names[int(k)]) for base, names in BASES.items() for k in (False, True)]
    cases = PUSHES + (push_cases(BEYOND) if beyond else ())
    rows = rows | (beyond or {})
    for ax, (group, label) in zip(axes.flat, GROUP_LABELS.items()):
        style(ax)
        for y, (base, k, name) in enumerate(lines):
            color = WITH if k else WITHOUT
            for case in (c for c in cases if c.group == group):
                stood = rows[case.name, base, k]["standing_again"] == "True"
                ax.scatter(case.force_N, y, s=60, marker="o" if stood else "x", lw=1.8,
                           color=color if stood else "#8a8a8a")
        ax.set_yticks(range(4), [name for *_, name in lines])
        ax.set_ylim(3.5, -0.5)
        ax.axhline(1.5, color=GRID, lw=1)
        forces = sorted(c.force_N for c in cases if c.group == group)
        ax.set_xticks(forces)
        if beyond:
            ax.set_xticks(forces[::3])
            official = max(GROUPS[group][5])
            if min(BEYOND[group]) > official:
                ax.axvline((official + min(BEYOND[group])) / 2, color=MUTED, lw=1, ls=":")
        ax.set_title(label, loc="left", fontsize=10, color=INK)
    for ax in axes[-1]:
        ax.set_xlabel("Push [N]", color=INK, fontsize=9.5)
    extra = (" Right of the dotted line, and 255 to 275 N with 6 kg front: follow-up."
             if beyond else "")
    fig.suptitle("Pushes on new cases. Dot: stood again. Grey x: did not.\n"
                 "Orange: without integral action. Blue: with it." + extra,
                 x=0.01, ha="left", fontsize=11.5, color=INK)
    return fig


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("folder", type=Path)
    folder = parser.parse_args().folder
    rows = load(folder / "test.csv")
    figures = {"loads": load_figure(rows), "pushes": push_figure(rows)}
    if (folder / "beyond.csv").exists():
        figures["pushes_with_follow_up"] = push_figure(rows, load(folder / "beyond.csv"))
    for name, figure in figures.items():
        for suffix in ("png", "pdf"):
            figure.savefig(folder / f"{name}.{suffix}", dpi=150)


if __name__ == "__main__":
    main()
