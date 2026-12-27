"""Prototype body-wrench LQR on Go2, simulation only (no DDS or SDK commands).

Uses perfect simulated body state, four assumed planted feet, nominal weight
support and model-based torque allocation, not a hardware state estimator.
Reuses the PD disturbance test bench and its measured metrics.
"""
import argparse
import math
import numpy as np
import mujoco

from controllers.wrench_lqr import allocate_wrench, discrete_lqr, grasp_matrix
from models.go2_params import load_params
from models.standing_model import standing_model, contact_jacobian
from simulation.pd_standing import FEET, get_layout
from simulation.push_test import DIRECTIONS, DT, describe, load_model, push
from simulation.read_lowstate import quaternion_to_rpy


class WrenchLQR:
    def __init__(self, model, data):
        self.model, self.data = model, data
        self.act, _, self.vadr, self.base = get_layout(mujoco, model)
        self.trunk = model.body("base_link").id
        self.params = load_params()
        sys = standing_model("wrench", "planted").discretize(DT)
        self.K = discrete_lqr(sys.A, sys.B)
        self.radius = np.max(np.abs(np.linalg.eigvals(sys.A-sys.B@self.K)))
        self.w0 = np.array([0, 0, self.params.mass*self.params.gravity, 0, 0, 0])
        self.f0 = np.linalg.pinv(grasp_matrix(self.params.feet)) @ self.w0
        self.last_force = self.f0.copy()
        self.lower, self.upper = model.actuator_ctrlrange[self.act].T
        self.p0 = self.point()
        self.constrained_steps = 0
        self.max_wrench_error = 0.0
        self.max_torque_fraction = 0.0
        self.min_contacts = 4

    def point(self):
        R = self.data.xmat[self.trunk].reshape(3, 3)
        return self.data.xpos[self.trunk] + R@self.params.com_from_base

    def state(self):
        p = self.point()
        jpos = np.zeros((3, self.model.nv))
        jrot = np.zeros_like(jpos)
        mujoco.mj_jac(self.model, self.data, jpos, jrot, p, self.trunk)
        rpy = quaternion_to_rpy(self.data.qpos[self.base+3:self.base+7])
        return np.r_[p-self.p0, rpy, jpos@self.data.qvel, jrot@self.data.qvel]

    def command(self):
        # mj_step integrates qpos; recompute kinematics and bias at current state.
        mujoco.mj_forward(self.model, self.data)
        p = self.point()
        x = self.state()
        w = self.w0 - self.K@x
        points = np.array([self.data.geom(f).xpos -
                           [0, 0, self.model.geom(f).size[0]] for f in FEET])
        J = contact_jacobian(self.model, self.data, points)[:, self.vadr]
        bias = self.data.qfrc_bias[self.vadr]
        result = allocate_wrench(w, points-p, J, bias, self.lower, self.upper,
                                 self.params.foot_friction, self.f0, self.last_force)
        self.last_force = result.forces
        self.constrained_steps += int(result.constrained)
        self.max_wrench_error = max(self.max_wrench_error,
            float(np.linalg.norm((result.achieved_wrench-w)/np.repeat([30., 5.], 3))))
        torque = np.clip(result.torques, self.lower, self.upper)
        self.max_torque_fraction = max(self.max_torque_fraction,
                                      float(np.max(np.abs(torque)/self.upper)))
        foot_ids = {self.model.geom(f).id for f in FEET}
        contacts = set()
        for c in self.data.contact:
            a, b = int(c.geom1), int(c.geom2)
            if a in foot_ids and self.model.geom_bodyid[b] == 0:
                contacts.add(a)
            if b in foot_ids and self.model.geom_bodyid[a] == 0:
                contacts.add(b)
        self.min_contacts = min(self.min_contacts, len(contacts))
        return result.torques, torque

    def diagnostics(self):
        return {"lqr_radius": float(self.radius),
                "allocation_constrained_steps": self.constrained_steps,
                "max_scaled_wrench_error": self.max_wrench_error,
                "max_torque_fraction": self.max_torque_fraction,
                "minimum_foot_contacts": self.min_contacts}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--force", type=float, default=0., help="push force in N; 0 tests standing")
    parser.add_argument("--direction", choices=DIRECTIONS, default="left")
    parser.add_argument("--delay-ms", type=float, default=0.)
    parser.add_argument("--payload", type=float, default=0.)
    parser.add_argument("--payload-x", type=float, default=0.)
    parser.add_argument("--slow", type=float, default=1.)
    args = parser.parse_args()
    if not all(math.isfinite(v) for v in vars(args).values() if isinstance(v, float)):
        parser.error("numeric options must be finite")
    if min(args.force, args.delay_ms, args.payload) < 0 or args.slow <= 0:
        parser.error("force, delay, payload must be nonnegative; slow must be positive")
    print("SIMULATION ONLY | full-state LQR | four assumed planted contacts | 2 ms step")
    print(f"push {args.force:g} N {args.direction}, delay {args.delay_ms:g} ms, payload {args.payload:g} kg")
    try:
        model = load_model(args.payload, args.payload_x)
        r = push(model, False, args.direction, args.force, delay=args.delay_ms/1000,
                 show=args.viewer, slow=args.slow, controller_factory=WrenchLQR)
    except (RuntimeError, ValueError) as e:
        print(f"CONTROLLER_STOP: {e}")
        return 1
    print(describe(r))
    for k, v in r.items():
        if isinstance(v, (int, float)):
            print(f"{k}: {v}")
    return int(r["failed"] or not math.isfinite(r.get("recovery_s", math.inf)))


if __name__ == "__main__":
    raise SystemExit(main())
