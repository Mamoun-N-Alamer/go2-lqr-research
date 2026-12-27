"""Standalone Go2 MuJoCo standing benchmark. No DDS or hardware connection."""
import argparse
import csv
import math
import os
import time
from contextlib import nullcontext
from pathlib import Path

import numpy as np
from controllers.joint_pd import joint_pd
from simulation.read_lowstate import JOINTS, quaternion_to_rpy, positive_float

ROOT = Path(__file__).resolve().parents[1]
# Set GO2_SCENE if the unitree_mujoco checkout is somewhere else.
SCENE = Path(os.environ.get(
    "GO2_SCENE", ROOT / "unitree_mujoco/unitree_robots/go2/scene.xml"))
FEET = ("FR", "FL", "RR", "RL")


def get_layout(mj, model):
    """Resolve actuator and joint addresses by name; reject unexpected models."""
    actuator = np.array([mj.mj_name2id(model, mj.mjtObj.mjOBJ_ACTUATOR, j) for j in JOINTS])
    joint = np.array([mj.mj_name2id(model, mj.mjtObj.mjOBJ_JOINT, j + "_joint") for j in JOINTS])
    if np.any(actuator < 0) or np.any(joint < 0) or model.nu != len(JOINTS):
        raise ValueError("expected exactly 12 named Go2 joint actuators")
    if not np.all(model.actuator_trnid[actuator, 0] == joint):
        raise ValueError("unexpected actuator-to-joint mapping")
    if not np.all(model.actuator_trntype[actuator] == mj.mjtTrn.mjTRN_JOINT):
        raise ValueError("expected joint transmissions")
    if not np.all(model.actuator_gear[actuator, 0] == 1):
        raise ValueError("expected unit actuator gearing")
    if not np.all(model.actuator_ctrllimited[actuator]):
        raise ValueError("expected bounded motor actuators")
    free = np.flatnonzero(model.jnt_type == mj.mjtJoint.mjJNT_FREE)
    if len(free) != 1:
        raise ValueError("expected one floating base")
    return actuator, model.jnt_qposadr[joint], model.jnt_dofadr[joint], int(model.jnt_qposadr[free[0]])


def set_standing_pose(mj, model, data, base):
    """Use the `home` joint angles, with the lowest foot just touching z = 0.

    The unmodified keyframe starts with the feet 18 mm below the floor.
    """
    key = mj.mj_name2id(model, mj.mjtObj.mjOBJ_KEY, "home")
    if key < 0:
        raise ValueError("Go2 home keyframe is missing")
    mj.mj_resetDataKeyframe(model, data, key)
    mj.mj_forward(model, data)
    data.qpos[base + 2] -= min(
        data.geom(foot).xpos[2] - model.geom(foot).size[0] for foot in FEET)
    mj.mj_forward(model, data)


def gravity_torques(mj, model, data, vadr):
    """Joint torques that hold the current pose at rest on four feet.

    The smallest foot forces that support the unactuated base are found first,
    then mapped to the joints. Uses the simulator's exact mass: a payload or
    model error is not compensated.
    """
    if np.any(data.qvel):
        raise ValueError("gravity torques require a robot at rest")
    base_dofs = np.setdiff1d(np.arange(model.nv), vadr)
    rows = []
    for foot in FEET:
        jac = np.zeros((3, model.nv))
        contact = data.geom(foot).xpos - [0, 0, model.geom(foot).size[0]]
        mj.mj_jac(model, data, jac, None, contact, model.geom(foot).bodyid[0])
        rows.append(jac)
    jac = np.vstack(rows)
    forces = np.linalg.pinv(jac[:, base_dofs].T) @ data.qfrc_bias[base_dofs]
    return (data.qfrc_bias - jac.T @ forces)[vadr]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path, default=SCENE)
    parser.add_argument("--duration", type=positive_float, default=15.0)
    parser.add_argument("--dt", type=positive_float, default=0.002)
    parser.add_argument("--kp", type=positive_float, default=80.0)
    parser.add_argument("--kd", type=positive_float, default=2.0)
    parser.add_argument("--gravity-compensation", action="store_true",
                        help="add the constant torques that hold the nominal pose")
    parser.add_argument("--csv", required=True, type=Path)
    parser.add_argument("--viewer", action="store_true")
    args = parser.parse_args()
    if args.dt > 0.01 or args.duration < args.dt:
        parser.error("require dt <= 0.01 s and duration >= dt")
    import mujoco
    model = mujoco.MjModel.from_xml_path(str(args.scene.resolve()))
    data = mujoco.MjData(model)
    act, qadr, vadr, base = get_layout(mujoco, model)
    model.opt.timestep = args.dt
    set_standing_pose(mujoco, model, data, base)
    feedforward = (gravity_torques(mujoco, model, data, vadr)
                   if args.gravity_compensation else np.zeros(len(JOINTS)))
    q_ref = data.qpos[qadr].copy()
    lower, upper = model.actuator_ctrlrange[act].T
    args.csv.parent.mkdir(parents=True, exist_ok=True)
    header = ["sim_time_s", "base_z_m", "roll_rad", "pitch_rad", "yaw_rad", "kp_Nm_rad", "kd_Nm_s_rad"]
    header += [f"{joint}_{quantity}" for quantity in
               ("q_rad", "dq_rad_s", "q_ref_rad", "tau_requested_Nm", "tau_cmd_Nm", "tau_ff_Nm")
               for joint in JOINTS]
    if args.viewer:
        import mujoco.viewer
    n = math.ceil(args.duration / args.dt)
    steps, saturated, status = 0, 0, "COMPLETE"
    print(f"SIMULATION ONLY | dt={args.dt:g} s | Kp={args.kp:g} | Kd={args.kd:g} | "
          f"gravity compensation={'on' if args.gravity_compensation else 'off'}")
    print("Holding the home joint reference (not a stand-up sequence).")
    try:
        with args.csv.open("x", newline="", encoding="utf-8") as file, (
            mujoco.viewer.launch_passive(model, data) if args.viewer else nullcontext(None)
        ) as viewer:
            writer = csv.writer(file)
            writer.writerow(header)
            for i in range(n):
                if viewer is not None and not viewer.is_running():
                    status = "VIEWER_CLOSED"
                    break
                start = time.monotonic()
                z = float(data.qpos[base + 2])
                rpy = quaternion_to_rpy(data.qpos[base + 3:base + 7])
                if not math.isfinite(z) or z < 0.12 or max(abs(rpy[0]), abs(rpy[1])) > math.radians(40):
                    status = "FALL_OR_TILT_LIMIT"
                    break
                q, dq = data.qpos[qadr].copy(), data.qvel[vadr].copy()
                requested, torque = joint_pd(q, dq, q_ref, args.kp, args.kd,
                                             lower, upper, feedforward)
                data.ctrl[act] = torque
                writer.writerow([data.time, z, *rpy, args.kp, args.kd, *q, *dq, *q_ref, *requested, *torque,
                                 *feedforward])
                saturated += int(np.count_nonzero(requested != torque))
                mujoco.mj_step(model, data)
                steps += 1
                if i % max(1, round(0.5 / args.dt)) == 0:
                    print(f"t={data.time:.2f} s | z={z:.3f} m | roll={math.degrees(rpy[0]):.2f} deg | pitch={math.degrees(rpy[1]):.2f} deg")
                if viewer is not None:
                    viewer.sync()
                    time.sleep(max(0.0, args.dt - (time.monotonic() - start)))
    except KeyboardInterrupt:
        status = "INTERRUPTED"
    finally:
        data.ctrl[:] = 0
    print(f"{status}: {steps}/{n} steps; saturated motor samples={saturated}")
    print(f"CSV: {args.csv}")
    return 0 if status == "COMPLETE" else 1


if __name__ == "__main__":
    raise SystemExit(main())
