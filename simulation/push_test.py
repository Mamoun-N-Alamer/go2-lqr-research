"""Repeatable push test for the standing PD baseline. Simulation only.

The robot settles, then a constant horizontal force acts on the trunk's centre
of mass for a short time. Every controller receives exactly the same pushes.

Table:  python -m simulation.push_test
Watch:  python -m simulation.push_test --viewer --force 100 --direction left

A payload is never known to the controller: gravity compensation always uses
the unloaded robot.
"""
import argparse
import math
import time
from collections import deque
from contextlib import nullcontext
from functools import lru_cache

import mujoco
import numpy as np

from controllers.joint_pd import joint_pd
from simulation.pd_standing import (
    FEET, SCENE, get_layout, gravity_torques, set_standing_pose
)
from simulation.read_lowstate import positive_float, quaternion_to_rpy

DT = 0.002          # s
SETTLE = 2.0        # s before the push
PUSH = 0.1          # s
OBSERVE = 4.0       # s after the push starts
KP, KD = 80.0, 2.0  # N m/rad, N m s/rad; chosen with pd_tuning.py
RECOVERED = 1.0     # deg, allowed deviation from the pose before the push
RATTLE = 0.5        # rad/s, RMS joint speed over the last 0.5 s of the test
DIRECTIONS = {"forward": (1, 0, 0), "backward": (-1, 0, 0),
              "left": (0, 1, 0), "right": (0, -1, 0)}
CONTROLLERS = {"pd": False, "pd+gravity": True}  # name: gravity compensation


def push(model, gravity, direction, force, kp=KP, kd=KD, delay=0.0,
         observe=OBSERVE, show=False, slow=1.0, controller_factory=None, trace=None):
    """Simulate one push and return its metrics; optionally show it.

    delay: time in s between measuring the joints and applying the torque.
    trace: optional callback receiving one record after each integrated step.
    """
    data = mujoco.MjData(model)
    act, qadr, vadr, base = get_layout(mujoco, model)
    set_standing_pose(mujoco, model, data, base)
    controller = controller_factory(model, data) if controller_factory else None
    feedforward = holding_torques() if gravity and controller is None else None
    pending = deque(maxlen=round(delay / DT) + 1)
    q_ref = data.qpos[qadr].copy()
    lower, upper = model.actuator_ctrlrange[act].T
    trunk = model.body("base_link").id
    vector = force * np.array(DIRECTIONS[direction], dtype=float)
    start, end = round(SETTLE / DT), round((SETTLE + PUSH) / DT)

    before = None
    nominal_z = float(data.qpos[base+2])
    expected_steps = round((SETTLE + observe) / DT)
    steps = observed_steps = 0
    min_contacts = post_min_contacts = 4
    contact_loss_steps = post_contact_loss_steps = 0
    peak = last_outside = tilt_squared = effort = 0.0
    speed = deque(maxlen=round(0.5 / DT))
    fell, saturated = False, 0
    if show:
        from mujoco.viewer import launch_passive
    with launch_passive(model, data) if show else nullcontext() as viewer:
        if show:  # draw the push as an arrow
            viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_PERTFORCE] = True
        for i in range(expected_steps):
            clock = time.monotonic()
            if show and not viewer.is_running():
                break
            rpy = np.degrees(quaternion_to_rpy(data.qpos[base + 3:base + 7]))
            if i == start:
                before = rpy, data.qpos[base:base + 2].copy(), feet_xy(data), float(data.qpos[base+2])
            if i >= start:
                deviation = np.abs(rpy - before[0])[:2].max()
                tilt_squared += np.sum((rpy - before[0])[:2] ** 2) * DT
                peak = max(peak, deviation)
                if deviation > RECOVERED:
                    last_outside = (i + 1 - start) * DT
            if data.qpos[base + 2] < 0.12 or np.abs(rpy[:2]).max() > 40:
                fell = True
                break
            if controller is None:
                requested, torque = joint_pd(data.qpos[qadr], data.qvel[vadr], q_ref,
                                             kp, kd, lower, upper, feedforward)
            else:
                requested, torque = controller.command()
            saturated += int(np.count_nonzero(requested != torque))
            pending.append(torque)
            data.ctrl[act] = pending[0]
            if start <= i < end:
                data.xfrc_applied[trunk, :3] = vector
            elif i == end:  # afterwards leave it alone, so mouse pushes work
                data.xfrc_applied[trunk, :3] = 0
            mujoco.mj_step(model, data)
            steps += 1
            # The contact list is from the dynamics evaluation of this step.
            # Count geometry contacts identically for PD and LQR, not force estimates.
            contacts = foot_contact_count(model, data)
            if trace is not None:
                angles = np.degrees(quaternion_to_rpy(data.qpos[base+3:base+7]))
                tau = data.ctrl[act].copy()
                utilization = motor_utilization(tau, lower, upper)
                contact_mu_min, contact_mu_max = foot_contact_friction(model, data)
                trace(dict(time_s=(i+1-start)*DT,
                           roll_deg=float(angles[0]), pitch_deg=float(angles[1]),
                           yaw_deg=float(angles[2]), base_z_m=float(data.qpos[base+2]),
                           height_error_mm=1000*(float(data.qpos[base+2])-nominal_z),
                           relative_roll_deg=float(angles[0]-before[0][0]) if before else float("nan"),
                           relative_pitch_deg=float(angles[1]-before[0][1]) if before else float("nan"),
                           contacts=contacts, applied_torque_squared_Nm2=float(tau@tau),
                           applied_max_torque_fraction=float(np.max(utilization)),
                           applied_motors_ge_99pct=int(np.count_nonzero(utilization >= .99)),
                           foot_contact_mu_min=contact_mu_min,
                           foot_contact_mu_max=contact_mu_max,
                           force_x_N=float(data.xfrc_applied[trunk,0]),
                           force_y_N=float(data.xfrc_applied[trunk,1])))
            min_contacts = min(min_contacts, contacts)
            contact_loss_steps += int(contacts < 4)
            if i >= start:
                observed_steps += 1
                post_min_contacts = min(post_min_contacts, contacts)
                post_contact_loss_steps += int(contacts < 4)
                effort += np.sum(data.ctrl[act] ** 2) * DT
            speed.append(np.mean(data.qvel[vadr] ** 2))
            if show:
                if not viewer.is_running():
                    break
                viewer.sync()
                time.sleep(max(0.0, DT * slow - (time.monotonic() - clock)))
        while show and viewer.is_running():  # keep the final pose on screen
            time.sleep(0.05)
    final_rpy = np.degrees(quaternion_to_rpy(data.qpos[base+3:base+7]))
    fell = bool(fell or data.qpos[base+2] < 0.12 or np.abs(final_rpy[:2]).max() > 40)
    completed = steps == expected_steps and not fell
    rattling = bool(completed and speed and math.sqrt(np.mean(speed)) > RATTLE)
    result = {"fell": fell, "rattling": rattling,
              "failed": fell or rattling or not completed,
              "completed": completed,
              "stop_reason": "fall" if fell else ("complete" if completed else "viewer_closed"),
              "observed_time_s": observed_steps * DT,
              "peak_deg": peak, "saturated": saturated,
              "nominal_base_z_m": nominal_z,
              "final_base_z_m": float(data.qpos[base+2]),
              "final_height_error_mm": 1000*(float(data.qpos[base+2])-nominal_z),
              "final_roll_deg": float(final_rpy[0]),
              "final_pitch_deg": float(final_rpy[1]),
              "minimum_foot_contacts": min_contacts if steps else None,
              "contact_loss_s": contact_loss_steps*DT,
              "postpush_minimum_foot_contacts": post_min_contacts if observed_steps else None,
              "postpush_contact_loss_s": post_contact_loss_steps*DT}
    if before is not None:
        settled = not result["failed"] and last_outside < observe - DT
        result |= {
            "recovery_s": last_outside if settled else math.inf,
            "prepush_base_z_m": before[3],
            "prepush_height_error_mm": 1000*(before[3]-nominal_z),
            "prepush_roll_deg": float(before[0][0]),
            "prepush_pitch_deg": float(before[0][1]),
            # Roll and pitch together, relative to the pose before the push.
            "tilt_rms_deg": math.sqrt(tilt_squared / (observed_steps*DT)) if observed_steps else math.nan,
            "effort": effort,  # integral of the summed squared torques, (N m)^2 s
            "yaw_deg": abs(quaternion_to_rpy(data.qpos[base + 3:base + 7])[2]
                           - math.radians(before[0][2])) * 180 / math.pi,
            "body_shift_mm": 1000 * np.linalg.norm(data.qpos[base:base + 2] - before[1]),
            "foot_slip_mm": 1000 * np.linalg.norm(feet_xy(data) - before[2], axis=1).max(),
        }
    if controller is not None:
        result.update({k: v for k, v in controller.diagnostics().items()
                       if k not in result})
    return result


def motor_utilization(torque, lower, upper):
    """Applied torque magnitude divided by its direction-specific motor bound."""
    torque, lower, upper = map(np.asarray, (torque, lower, upper))
    if np.any(lower >= 0) or np.any(upper <= 0):
        raise ValueError("expected motor limits that straddle zero")
    return np.where(torque >= 0, torque / upper, torque / lower)


def foot_contact_friction(model, data):
    """Observed min/max tangential coefficients at foot-world contacts, or None."""
    foot_ids = {model.geom(f).id for f in FEET}
    values = []
    for contact in data.contact:
        a, b = int(contact.geom1), int(contact.geom2)
        if ((a in foot_ids and model.geom_bodyid[b] == 0)
                or (b in foot_ids and model.geom_bodyid[a] == 0)):
            values.extend(contact.friction[:2])
    return (float(min(values)), float(max(values))) if values else (None, None)


def foot_contact_count(model, data):
    """Number of feet with detected world-geometry contact (not load-bearing force)."""
    foot_ids = {model.geom(f).id for f in FEET}
    contacts = set()
    for c in data.contact:
        a, b = int(c.geom1), int(c.geom2)
        if a in foot_ids and model.geom_bodyid[b] == 0:
            contacts.add(a)
        if b in foot_ids and model.geom_bodyid[a] == 0:
            contacts.add(b)
    return len(contacts)


def feet_xy(data):
    return np.array([data.geom(foot).xpos[:2] for foot in FEET])


def load_model(payload=0.0, payload_x=0.0):
    """Load the scene, optionally with a box of `payload` kg on the back."""
    spec = mujoco.MjSpec.from_file(str(SCENE))
    if payload:
        box = spec.body("base_link").add_body(name="payload", pos=[payload_x, 0, 0.10])
        box.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[0.08, 0.08, 0.04],
                     mass=payload, contype=0, conaffinity=0, rgba=[0.9, 0.4, 0.1, 1])
    model = spec.compile()
    model.opt.timestep = DT
    return model


@lru_cache
def holding_torques():
    """Gravity-compensation torques of the unloaded robot."""
    model = load_model()
    data = mujoco.MjData(model)
    _, _, vadr, base = get_layout(mujoco, model)
    set_standing_pose(mujoco, model, data, base)
    return gravity_torques(mujoco, model, data, vadr)


def largest_push(model, gravity, direction, step=20.0, max_force=600.0, **options):
    """Raise the force until the robot falls or keeps rattling; return the last good one."""
    force = step
    while force <= max_force and not push(model, gravity, direction, force, **options)["failed"]:
        force += step
    return force - step


def describe(result):
    if result["fell"]:
        return f"FELL       (motor limit reached {result['saturated']} times)"
    if not result.get("completed", True):
        return f"INCOMPLETE ({result.get('stop_reason', 'unknown')})"
    if "recovery_s" not in result:
        return "stopped before the push"
    if result["rattling"]:
        return (f"RATTLING   (still shaking at the end, body shift "
                f"{result['body_shift_mm']:.0f} mm, motor limit {result['saturated']})")
    recovery = result["recovery_s"]
    recovery = f"{recovery:.2f} s" if math.isfinite(recovery) else "never"
    return (f"peak tilt {result['peak_deg']:5.2f} deg | recovered {recovery:>6} | "
            f"body shift {result['body_shift_mm']:6.1f} mm | "
            f"foot slip {result['foot_slip_mm']:6.1f} mm | "
            f"motor limit {result['saturated']}")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--viewer", action="store_true", help="watch one push")
    parser.add_argument("--controller", choices=CONTROLLERS, default="pd+gravity")
    parser.add_argument("--direction", choices=DIRECTIONS, default="left")
    parser.add_argument("--force", type=positive_float, default=60.0, help="N")
    parser.add_argument("--observe", type=positive_float, default=OBSERVE,
                        help="time after the push, s; use e.g. 60 to push by hand")
    parser.add_argument("--slow", type=positive_float, default=1.0,
                        help="slow-motion factor for the viewer, e.g. 4")
    parser.add_argument("--step", type=positive_float, default=20.0,
                        help="force increment of the limit search, N")
    parser.add_argument("--max-force", type=positive_float, default=600.0, help="N")
    parser.add_argument("--kp", type=positive_float, default=KP, help="N m/rad")
    parser.add_argument("--kd", type=positive_float, default=KD, help="N m s/rad")
    parser.add_argument("--delay-ms", type=float, default=0.0, help="control delay")
    parser.add_argument("--payload", type=float, default=0.0, help="kg on the back")
    parser.add_argument("--payload-x", type=float, default=0.0,
                        help="payload position, m forward of the trunk origin")
    args = parser.parse_args()
    if args.delay_ms < 0 or args.payload < 0:
        parser.error("delay and payload cannot be negative")
    model = load_model(args.payload, args.payload_x)
    options = {"kp": args.kp, "kd": args.kd, "delay": args.delay_ms / 1000,
               "observe": args.observe}
    print(f"SIMULATION ONLY | push lasts {PUSH:g} s | Kp={args.kp:g} | Kd={args.kd:g} | "
          f"delay={args.delay_ms:g} ms | payload={args.payload:g} kg")

    if args.viewer:
        print(f"{args.controller}, {args.direction}, {args.force:g} N. "
              f"The push comes after {SETTLE:g} s. Close the window to finish.\n"
              "Pushing with the mouse is possible, but changes the printed result.")
        print(describe(push(model, CONTROLLERS[args.controller], args.direction,
                            args.force, show=True, slow=args.slow, **options)))
        return

    print(f"\nSame push for both: {args.force:g} N ({args.force * PUSH:g} N s)")
    for direction in DIRECTIONS:
        for name, gravity in CONTROLLERS.items():
            print(f"{direction:9s}{name:11s}",
                  describe(push(model, gravity, direction, args.force, **options)))

    print(f"\nLargest push survived, tested every {args.step:g} N")
    for direction in DIRECTIONS:
        for name, gravity in CONTROLLERS.items():
            survived = largest_push(model, gravity, direction, args.step,
                                    args.max_force, **options)
            note = " (search limit)" if survived + args.step > args.max_force else ""
            print(f"{direction:9s}{name:11s} {survived:5.0f} N "
                  f"= {survived * PUSH:5.1f} N s{note}")


if __name__ == "__main__":
    main()

