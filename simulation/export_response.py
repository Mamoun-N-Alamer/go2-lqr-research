"""Export actual nonlinear simulation response samples for MATLAB (no robot commands)."""
import argparse
import csv
from pathlib import Path
from simulation.lqr_robustness import QUICK, Scenario, show
from simulation.lqr_standing import WrenchLQR
from simulation.push_test import DT, push, load_model
import math

def save_csv(path, rows):
    with path.open("x", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
        w.writeheader()
        w.writerows(rows)

def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    if any(a.output.iterdir()):
        p.error("Choose an empty output directory")
    cases = (*QUICK, Scenario("forward_10ms","forward",delay_ms=10),
             Scenario("backward_10ms","backward",delay_ms=10))
    summary = []
    for case in cases:
        for name in ("pd+gravity","lqr"):
            samples = []
            res = push(load_model(case.payload_kg,case.payload_x_m), name=="pd+gravity",
                       case.direction,case.force_N,delay=case.delay_ms/1000,
                       controller_factory=WrenchLQR if name=="lqr" else None,
                       trace=samples.append)
            status = ("fall" if res["fell"] else "incomplete" if not res["completed"] else
                      "rattling" if res["rattling"] else "tilt_recovered" if
                      math.isfinite(res.get("recovery_s",math.inf)) else "tilt_not_recovered")
            row = dict(vars(case),controller=name,dt_s=DT,status=status,**res)
            show(row)
            save_csv(a.output/f'{case.name}_{"pd" if name=="pd+gravity" else "lqr"}.csv',samples)
            summary.append(row)
    save_csv(a.output/"summary.csv",summary)

if __name__ == "__main__":
    main()
