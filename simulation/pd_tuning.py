"""Choose the PD gains by a stated rule, then show the result. Simulation only.

Rule, for PD with gravity compensation and a 10 ms control delay:
  1. Reject gains that fall, keep rattling or do not recover from a 60 N push in any direction,
     without payload and with an unknown 5 kg payload.
  2. Find the largest survived push to the left, the weakest direction.
  3. Among gains within one 20 N step of the best, take the fastest recovery
     from the 60 N push to the left.
The largest delay tolerated with that push is also reported, but not used.

Result, 2026-12-24: the rule chose Kp=120, Kd=2, which tolerates 12 ms. The
baseline uses Kp=80, Kd=2 instead: it survives a larger push and tolerates 16 ms.
The delay is an assumption, not a measurement: without one, a simulation favours
unrealistically high gains.

Run: python -m simulation.pd_tuning            (add --no-view to skip the viewer)
"""
import argparse
import math

from simulation.push_test import (
    DIRECTIONS, describe, largest_push, load_model, push
)

START_KP, START_KD = 50.0, 3.5  # gains before tuning
KP_VALUES = (30.0, 50.0, 80.0, 120.0)
KD_VALUES = (2.0, 3.5, 5.0, 8.0)
DELAY = 0.010   # s
MAX_DELAY = 0.030  # s, end of the delay search
FORCE = 60.0    # N
PAYLOAD = 5.0   # kg
STEP = 20.0     # N


def evaluate(empty, loaded, kp, kd):
    options = {"kp": kp, "kd": kd, "delay": DELAY}
    results = {(label, d): push(model, True, d, FORCE, **options)
               for label, model in (("empty", empty), ("loaded", loaded))
               for d in DIRECTIONS}
    failed = [f"{label} {d}" for (label, d), r in results.items()
              if r["failed"] or not math.isfinite(r["recovery_s"])]
    left = results["empty", "left"]
    margin = DELAY
    while not failed and margin < MAX_DELAY and not push(
            empty, True, "left", FORCE, kp=kp, kd=kd, delay=margin + 0.002)["failed"]:
        margin += 0.002
    return {"margin": margin, "kp": kp, "kd": kd, "failed": failed, "recovery": left["recovery_s"],
            "peak": left["peak_deg"],
            "limit": 0.0 if failed else largest_push(empty, True, "left", STEP, **options)}


def choose(rows):
    valid = [r for r in rows if not r["failed"]]
    if not valid:
        return None
    best = max(r["limit"] for r in valid)
    return min((r for r in valid if r["limit"] >= best - STEP),
               key=lambda r: r["recovery"])


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--no-view", action="store_true")
    args = parser.parse_args()
    empty, loaded = load_model(), load_model(PAYLOAD)
    print(f"SIMULATION ONLY | PD + gravity | delay {1000 * DELAY:g} ms | "
          f"{FORCE:g} N push | payload check {PAYLOAD:g} kg")
    print("  Kp    Kd | left: limit  recovery  peak tilt  tolerated delay")
    rows = []
    for kp in KP_VALUES:
        for kd in KD_VALUES:
            row = evaluate(empty, loaded, kp, kd)
            rows.append(row)
            text = (f"rejected: {', '.join(row['failed'])}" if row["failed"] else
                    f"{row['limit']:9.0f} N {row['recovery']:7.2f} s {row['peak']:8.2f} deg "
                    f"{1000 * row['margin']:9.0f} ms")
            print(f"{kp:4.0f} {kd:5.1f} | {text}", flush=True)
    chosen = choose(rows)
    if chosen is None:
        print("No gains passed the rule.")
        return
    print(f"Chosen by the rule: Kp={chosen['kp']:g}, Kd={chosen['kd']:g}")
    if args.no_view:
        return
    views = [("starting gains", START_KP, START_KD), ("chosen gains", chosen["kp"], chosen["kd"])]
    for label, kp, kd in views:
        print(f"\nViewer: {label}, Kp={kp:g}, Kd={kd:g}, {FORCE:g} N to the left, "
              "4x slow motion. Close the window to continue. "
              "Do not push with the mouse here, or the result changes.", flush=True)
        print(describe(push(empty, True, "left", FORCE, kp=kp, kd=kd, delay=DELAY,
                            show=True, slow=4)))


if __name__ == "__main__":
    main()
