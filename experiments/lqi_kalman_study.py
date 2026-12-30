"""Simulation-only DLQI comparison and zero-delay sensor observer screening.

Run: python -m experiments.lqi_kalman_study --output results/lqi_kalman_mujoco
Viewer: python -m experiments.lqi_kalman_study --show dlqi --case rear_static
"""
import argparse
import json
from pathlib import Path
import numpy as np

from controllers.dlqi import design, baseline_gain
from controllers.qp_diagnostics import ForcePlanError
from experiments.body_pd_study import configuration
from experiments.lqi_kalman_linear import nominal, STATE
from experiments.lqr_v2_gain_study import classify
from experiments.lqr_v3_validation import ValidationCase, TraceStats
from experiments.push_limit import survived, standing_again
from experiments.research_diagnostics import provenance, write_csv
from models.standing_model import standing_model
from simulation.dlqi_standing import WrenchLQI
from simulation.integral_action import with_integral
from simulation.push_test import DT, load_model, push
from simulation.standing_observer import ShadowObserver

OBSERVE = 12.
MODES = ("v3", "v3_integral", "dlqi")
# Fixed before nonlinear tests. Selected moderate conditions, not held-out claims.
CASES = (
    ValidationCase("unloaded_static", "load", "left", 0, 0),
    ValidationCase("center_static", "load", "left", 0, 0, 5),
    ValidationCase("rear_static", "load", "left", 0, 0, 5, -.10),
    ValidationCase("front_static", "load", "left", 0, 16, 7, .10),
    ValidationCase("nominal_left", "push", "left", 60, 0),
    ValidationCase("center_left", "push", "left", 60, 16, 5),
    ValidationCase("rear_forward", "push", "forward", 100, 12, 5, -.10),
    ValidationCase("unloaded_delay", "push", "left", 60, 24),
    ValidationCase("center_delay", "push", "left", 60, 30, 5),
)


def verify_model():
    A, B, C, dt, digest = nominal()
    live = standing_model("wrench", "planted").discretize(DT)
    if (not np.isclose(dt, DT) or not all(np.allclose(u, v, atol=1e-9, rtol=1e-7)
            for u,v in ((A,live.A),(B,live.B),(C,live.C)))):
        raise RuntimeError("live nominal model differs from archived export; do not mix gains")
    return A, B, C, dt, digest


def flat_floor(model):
    """Disable and hide static non-floor world geometry; leave the robot unchanged."""
    floor = model.geom("floor").id
    mask = (model.geom_bodyid == 0)
    mask[floor] = False
    ids = np.flatnonzero(mask)
    if np.any(np.isin(model.pair_geom1, ids) | np.isin(model.pair_geom2, ids)):
        raise RuntimeError("explicit contact pair references a removed obstacle")
    model.geom_contype[ids] = 0
    model.geom_conaffinity[ids] = 0
    model.geom_rgba[ids, 3] = 0
    return len(ids)


def run_one(case, mode, sys, folder=None, show=False):
    A,B,C,dt,_ = sys
    K = baseline_gain(A,B)
    lqi = design(A,B,dt)
    setup = configuration("v3_lqr", {"v3_lqr": K},
                          {"v3_lqr": float(max(abs(np.linalg.eigvals(A-B@K))))})
    factory = setup["controller_factory"]
    if mode == "v3_integral":
        factory = with_integral(factory, 1.)  # Noor's selected V3 Ti
    elif mode == "dlqi":
        base = factory
        factory = lambda m,d, base=base: WrenchLQI(base(m,d),lqi,dt)
    holder = []
    # No delayed wrench proxy: shadow only for zero delay, always full-state control.
    if mode == "dlqi" and case.delay_ms == 0:
        base = factory
        def factory(m,d):
            obs = ShadowObserver(base(m,d),A,B,C)
            holder.append(obs)
            return obs
    setup["controller_factory"] = factory
    model = load_model(case.payload_kg, case.payload_x_m)
    removed = flat_floor(model)
    row = vars(case).copy() | dict(controller=mode, dt_s=dt, obstacles_disabled=removed)
    stats, trace = TraceStats(), []
    def collect(sample):
        stats.add(sample)
        trace.append({k: sample[k] for k in ("time_s","roll_deg","pitch_deg","height_error_mm",
                                             "relative_roll_deg","relative_pitch_deg","contacts",
                                             "applied_max_torque_fraction","desired_fz","planned_fz")})
    try:
        result = push(model, direction=case.direction, force=case.force_N,
                      delay=case.delay_ms/1000, observe=OBSERVE, show=show, slow=1.,
                      trace=collect, **setup)
        row.update(result, status=classify(result))
    except ForcePlanError as e:
        row.update(status="controller_stop", error=str(e))
        if folder is not None:
            e.save(folder/"qp_failure.npz", case=case.name, controller=mode)
    row.update(stats.metrics(None))
    row["survived"], row["standing_again"] = survived(row), standing_again(row)
    row["peak_absolute_tilt_deg"] = max((max(abs(r["roll_deg"]),abs(r["pitch_deg"]))
                                         for r in trace), default=None)
    if folder is not None:
        write_csv(folder/"response.csv",trace)
    if holder and holder[0].samples:
        samples = holder[0].samples
        data = [dict(time_s=t, contacts=n, **{"true_"+k:float(v) for k,v in zip(STATE,x)},
                     **{"estimate_"+k:float(v) for k,v in zip(STATE,h)},
                     measured_roll=float(y[0]), measured_pitch=float(y[1]))
                for t,x,h,y,n in samples]
        if folder is not None:
            write_csv(folder/"observer.csv",data)
        errors = np.array([h-x for _,x,h,_,n in samples if n == 4])
        row["observer_four_contact_samples"] = len(errors)
        if len(errors):
            rms = np.sqrt(np.mean(errors**2,axis=0))
            row.update(observer_z_rmse_mm=float(1000*rms[2]),
                       observer_roll_rmse_deg=float(np.degrees(rms[3])),
                       observer_pitch_rmse_deg=float(np.degrees(rms[4])))
    print(case.name, mode, row["status"], "stood", row["standing_again"],
          "height mm", row.get("final_height_error_mm"), "pitch deg",
          row.get("final_pitch_deg"), flush=True)
    return row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    group = p.add_mutually_exclusive_group(required=True)
    group.add_argument("--output", type=Path)
    group.add_argument("--show", choices=MODES)
    p.add_argument("--case", choices=[c.name for c in CASES])
    a = p.parse_args()
    sys = verify_model()
    cases = [c for c in CASES if a.case is None or a.case==c.name]
    if a.show:
        if not a.case:
            p.error("--show requires --case")
        run_one(cases[0],a.show,sys,show=True)
        return
    a.output.mkdir(parents=True,exist_ok=False)
    (a.output/"provenance.json").write_text(json.dumps(provenance() | {
        "design_reference_sha256":sys[-1],"cases":[vars(c) for c in cases],
        "modes":MODES,"observation_s":OBSERVE,"nominal_heading":0,
        "scene":"static obstacles disabled; vendor contact/friction unchanged",
        "observer":"shadow, zero delay only, added uncalibrated noise"},indent=2)+"\n")
    rows = []
    for case in cases:
        for mode in MODES:
            folder = a.output/(case.name+"__"+mode)
            folder.mkdir()
            rows.append(run_one(case,mode,sys,folder))
    write_csv(a.output/"summary.csv",rows)
    for mode in MODES:
        matches=[r for r in rows if r["controller"]==mode]
        print(mode, "stood", sum(r["standing_again"] for r in matches), "/",len(matches),
              "survived",sum(r["survived"] for r in matches))
    print("Simulation screen, not validated hardware or reliability.")


if __name__ == "__main__":
    main()
