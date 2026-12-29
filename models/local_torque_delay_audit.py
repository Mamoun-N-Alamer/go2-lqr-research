"""Numerical tangent of the actual Go2 torque plant and V3 policy; simulation only."""
import argparse
import csv
import json
from collections import deque
from copy import copy
from pathlib import Path

import mujoco
import numpy as np

from experiments.lqr_v2_axis_study import options
from experiments.lqr_v3_validation import PROFILES
from experiments.research_diagnostics import provenance
from simulation.pd_standing import get_layout, set_standing_pose
from simulation.push_test import DT, load_model, foot_contact_count
from simulation.read_lowstate import quaternion_to_rpy

PROFILE = next(p for p in PROFILES if p.name == "v3_candidate")
OPERATING_POINTS = ((0, 0), (0, 34), (5, 0), (5, 34))
DELAYS = (0, 10, 12, 14, 16, 24, 32, 34)
EPSILONS = (1e-6, 1e-5, 1e-4)
SETTLE_S = 14.


def augmented_map(A, B, C, delay_steps):
    """z+ = Az + B u[k-d], u = Cz; oldest input stored last."""
    n, m = B.shape
    if int(delay_steps) != delay_steps or delay_steps < 0:
        raise ValueError("expected nonnegative integer delay steps")
    if delay_steps == 0:
        return A + B @ C
    F = np.zeros((n + m*delay_steps, n + m*delay_steps))
    F[:n, :n], F[:n, -m:] = A, B
    F[n:n+m, :n] = C
    F[n+m:, n:-m] = np.eye(m*(delay_steps-1))
    return F


def state_delta(model, ref, other):
    """Tangent qpos difference (not raw quaternion subtraction), then qvel."""
    dq = np.empty(model.nv)
    mujoco.mj_differentiatePos(model, dq, 1., ref.qpos, other.qpos)
    return np.r_[dq, other.qvel-ref.qvel]


def perturb(model, data, j, eps):
    d = copy(data)
    if j < model.nv:
        dx = np.zeros(model.nv)
        dx[j] = eps
        mujoco.mj_integratePos(model, d.qpos, dx, 1.)
    else:
        d.qvel[j-model.nv] += eps
    return d


def contact_signature(data):
    """Diagnostic: detect changes of contact pairs and solver constraint states."""
    contacts = tuple(sorted((min(int(c.geom1),int(c.geom2)),
                             max(int(c.geom1),int(c.geom2))) for c in data.contact))
    constraints = tuple(zip(map(int, data.efc_type[:data.nefc]),
                            map(int, data.efc_id[:data.nefc]),
                            map(int, data.efc_state[:data.nefc])))
    return contacts, constraints


def plant_step(model, data, act, tau):
    """Same forward-before-torque then mj_step order as the push benchmark."""
    d = copy(data)
    mujoco.mj_forward(model,d)
    d.ctrl[act] = tau
    mujoco.mj_step(model,d)
    return d


def policy_step(controller, data):
    # Preserve p0, q_ref, K, nominal parameters and foot-center offset.
    # WrenchLQR2's other mutable fields are diagnostic counters/last command.
    c = copy(controller)
    c.data = copy(data)
    _, u = c.command()
    return u.copy(), contact_signature(c.data)


def finite_differences(model, data, act, tau, command, eps):
    """Plant and policy central tangents plus one-sided and regime diagnostics.

    All evaluations start from independent identical simulator snapshots.
    Warmstart is copied, not included as an independent state. No activation
    dynamics or external disturbance are permitted in this diagnostic.
    """
    if model.na or not np.isfinite(eps) or eps <= 0:
        raise ValueError("requires no actuator activation state and positive epsilon")
    n, m = 2*model.nv, len(act)
    ref = plant_step(model,data,act,tau)
    u0, s0 = command(data)
    p0 = contact_signature(ref)
    Ap, Am = np.zeros((n,n)), np.zeros((n,n))
    Bp, Bm = np.zeros((n,m)), np.zeros((n,m))
    Cp, Cm = np.zeros((m,n)), np.zeros((m,n))
    plant_switches = policy_switches = 0
    for j in range(n):
        plus, minus = perturb(model,data,j,eps), perturb(model,data,j,-eps)
        fp, fm = plant_step(model,plus,act,tau), plant_step(model,minus,act,tau)
        Ap[:,j] = state_delta(model,ref,fp)/eps
        Am[:,j] = -state_delta(model,ref,fm)/eps
        plant_switches += int(contact_signature(fp) != p0) + int(contact_signature(fm) != p0)
        up, sp = command(plus)
        um, sm = command(minus)
        Cp[:,j], Cm[:,j] = (up-u0)/eps, (u0-um)/eps
        policy_switches += int(sp != s0) + int(sm != s0)
    # Input perturbations are in Nm; a larger numerical step is useful for
    # distinguishing the tiny one-step state increments of a 2 ms integrator.
    du = 10*eps
    for j in range(m):
        vector = np.zeros(m)
        vector[j] = du
        fp = plant_step(model,data,act,tau+vector)
        fm = plant_step(model,data,act,tau-vector)
        Bp[:,j] = state_delta(model,ref,fp)/du
        Bm[:,j] = -state_delta(model,ref,fm)/du
        plant_switches += int(contact_signature(fp) != p0) + int(contact_signature(fm) != p0)
    A, B, C = (Ap+Am)/2, (Bp+Bm)/2, (Cp+Cm)/2
    def asym(p,m,d):
        return float(np.linalg.norm(p-m)/max(np.linalg.norm(d),1e-12))
    return A,B,C,dict(A_asymmetry=asym(Ap,Am,A), B_asymmetry=asym(Bp,Bm,B),
                      C_asymmetry=asym(Cp,Cm,C), plant_signature_changes=plant_switches,
                      policy_signature_changes=policy_switches)


def settle(payload, delay):
    model = load_model(payload,0.)
    data = mujoco.MjData(model)
    act, _, _, base = get_layout(mujoco, model)
    set_standing_pose(mujoco, model, data, base)
    ctrl = options(PROFILE, stance_only_bounds=True)["controller_factory"](model,data)
    queue = deque(maxlen=round(delay/(1000*DT))+1)
    for _ in range(round(SETTLE_S/DT)):
        _, u = ctrl.command()
        queue.append(u.copy())
        data.ctrl[act] = queue[0]
        mujoco.mj_step(model,data)
        rpy = np.degrees(quaternion_to_rpy(data.qpos[base+3:base+7]))
        if data.qpos[base+2] < .12 or max(abs(rpy[:2])) > 40:
            raise RuntimeError("fell while settling")
    u0, _ = policy_step(ctrl,data)
    queue.append(u0)
    tau = queue[0]
    ref = plant_step(model,data,act,tau)
    drift = state_delta(model,data,ref)
    meta = dict(payload_kg=payload, settled_delay_ms=delay, settled_time_s=SETTLE_S,
                contacts=foot_contact_count(model,ref), max_qvel=float(np.max(np.abs(data.qvel))),
                one_step_pose_drift_norm=float(np.linalg.norm(drift[:model.nv])),
                one_step_velocity_drift_norm=float(np.linalg.norm(drift[model.nv:])),
                command_applied_gap_Nm=float(np.max(np.abs(u0-tau))),
                min_torque_margin_Nm=float(np.min(np.minimum(tau-ctrl.lower,ctrl.upper-tau))),
                nominal_dof_damping=model.dof_damping.tolist(),
                dof_frictionloss=model.dof_frictionloss.tolist(),
                qpos=data.qpos.tolist(),qvel=data.qvel.tolist(),applied_tau=tau.tolist(),
                command_tau=u0.tolist())
    return model,data,act,ctrl,tau,meta


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output", type=Path, required=True)
    args = p.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    (args.output/"provenance.json").write_text(json.dumps(provenance(),indent=2))
    rows, snapshots = [], []
    for mass,delay in OPERATING_POINTS:
        print(f"Settling: {mass} kg at {delay} ms",flush=True)
        try:
            model,data,act,ctrl,tau,meta = settle(mass,delay)
        except (RuntimeError,ValueError,FloatingPointError) as exc:
            snapshots.append(dict(payload_kg=mass,settled_delay_ms=delay,error=str(exc)))
            continue
        snapshots.append(meta)
        if meta["contacts"] != 4 or meta["min_torque_margin_Nm"] <= .001:
            meta["skipped"] = "not four-contact interior actuator operating point"
            continue
        for eps in EPSILONS:
            print(f"  finite differences eps={eps:g}",flush=True)
            try:
                A,B,C,diag = finite_differences(model,data,act,tau,
                                                 lambda d: policy_step(ctrl,d),eps)
            except (RuntimeError,ValueError,FloatingPointError) as exc:
                rows.append(dict(payload_kg=mass,settled_delay_ms=delay,epsilon=eps,error=str(exc)))
                continue
            np.savez_compressed(args.output/f"m{mass}_d{delay}_eps{eps:g}.npz",A=A,B=B,C=C)
            for d in DELAYS:
                eig = np.linalg.eigvals(augmented_map(A,B,C,round(d/(1000*DT))))
                order = np.argsort(np.abs(eig))[::-1]
                lead = eig[order[0]]
                rows.append(dict(payload_kg=mass,settled_delay_ms=delay,epsilon=eps,
                                 evaluated_delay_ms=d,radius=float(abs(lead)),
                                 roots_above_1p0001=int(np.count_nonzero(np.abs(eig)>1.0001)),
                                 roots_near_unit=int(np.count_nonzero(np.abs(np.abs(eig)-1)<=.0001)),
                                 leading_real=float(lead.real),leading_imag=float(lead.imag),**diag))
    (args.output/"snapshots.json").write_text(json.dumps(snapshots,indent=2))
    if rows:
        with (args.output/"local_radius.csv").open("x",newline="") as f:
            w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
            w.writeheader(); w.writerows(rows)
    print("Local finite-difference sensitivity, not a stability proof. Check drift, epsilon and regime changes.")
    print("Near-unit roots can include unconstrained global translations; no stable/unstable label assigned.")


if __name__ == "__main__":
    main()
