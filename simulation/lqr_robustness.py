"""Compare the unchanged PD+gravity and LQR controllers under model mismatch.

Simulation only. Record both relative disturbance rejection and absolute
nominal-pose error. No hardware, DDS, or live robot commands are used.
"""
import argparse
import csv
import math
from dataclasses import dataclass
from pathlib import Path

from simulation.lqr_standing import WrenchLQR
from simulation.push_test import DT, load_model, push


@dataclass(frozen=True)
class Scenario:
    name: str
    direction: str
    force_N: float = 60.
    delay_ms: float = 0.
    payload_kg: float = 0.
    payload_x_m: float = 0.


QUICK = (
    Scenario("nominal", "left", delay_ms=10),
    Scenario("delay_20ms", "left", delay_ms=20),
    Scenario("center_payload", "left", delay_ms=10, payload_kg=5),
    Scenario("rear_payload", "backward", delay_ms=10, payload_kg=5, payload_x_m=-.15),
)


def scenarios(full=False):
    if not full:
        return QUICK
    return tuple(Scenario(f"{label}_{direction}_{delay}ms", direction,
                          delay_ms=delay, payload_kg=mass, payload_x_m=px)
                 for label,mass,px in (("nominal",0.,0.),("center",5.,0.),("rear",5.,-.15))
                 for direction in ("left","forward","backward")
                 for delay in (0,10,16,20,30))


def run_case(case, name):
    factory = WrenchLQR if name == "lqr" else None
    row = vars(case).copy()
    row.update(controller=name, dt_s=DT)
    try:
        result = push(load_model(case.payload_kg, case.payload_x_m),
                      name=="pd+gravity", case.direction, case.force_N,
                      delay=case.delay_ms/1000, controller_factory=factory)
    except (RuntimeError, ValueError, FloatingPointError) as e:
        return row | {"status":"controller_stop", "error":str(e)}
    row.update(result)
    if "prepush_base_z_m" not in result:
        row.pop("peak_deg", None)
    if result["fell"]:
        row["status"] = "fall"
    elif not result["completed"]:
        row["status"] = "incomplete"
    elif result["rattling"]:
        row["status"] = "rattling"
    elif not math.isfinite(result.get("recovery_s", math.inf)):
        row["status"] = "tilt_not_recovered"
    else:
        row["status"] = "tilt_recovered"
    return row


def show(row):
    def val(k, spec=".2f"):
        v = row.get(k)
        if v is None:
            return "-"
        return format(v, spec) if math.isfinite(v) else "never"
    print(f"{row['name']:16s} {row['controller']:11s} "
          f"{val('peak_deg'):>7} {val('recovery_s', '.3f'):>9} "
          f"{val('prepush_height_error_mm'):>9} {val('final_height_error_mm'):>9} "
          f"{val('final_pitch_deg'):>8} {val('minimum_foot_contacts','d'):>8} "
          f"{val('postpush_contact_loss_s','.3f'):>9} {row['status']}", flush=True)
    if row.get("error"):
        print(f"  {row['error']}", flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--full", action="store_true", help="90 runs across delay/payload/direction")
    p.add_argument("--csv", type=Path, help="optional full metrics CSV; will not overwrite")
    a = p.parse_args()
    if a.csv and a.csv.exists():
        p.error("CSV already exists; choose a new file")
    print("SIMULATION ONLY | 60 N for 0.1 s | 2 ms sample time")
    print("case             controller  peak°   recover[s] pre-z[mm] fin-z[mm] pitch[°] minfeet  loss[s] status")
    rows = []
    for case in scenarios(a.full):
        for name in ("pd+gravity","lqr"):
            row = run_case(case,name)
            rows.append(row)
            show(row)
    if a.csv:
        a.csv.parent.mkdir(parents=True, exist_ok=True)
        fields = list(dict.fromkeys(k for row in rows for k in row))
        with a.csv.open("x", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, fieldnames=fields)
            w.writeheader()
            w.writerows(rows)
        print(f"Full metrics: {a.csv}")
    print("Height errors are signed deviations from corrected nominal base height.")
    print("Recovery is relative to pre-push tilt, not absolute posture.")
    print("Contact loss is detected geometry contact, not measured load support.")


if __name__ == "__main__":
    main()
