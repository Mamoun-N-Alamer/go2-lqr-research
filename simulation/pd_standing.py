"""Standalone Go2 MuJoCo standing benchmark. No DDS or hardware connection."""
import argparse
import csv
import math
import time
from contextlib import nullcontext
from pathlib import Path

import numpy as np
from controllers.joint_pd import joint_pd
from simulation.read_lowstate import JOINTS, quaternion_to_rpy, positive_float

ROOT = Path(__file__).resolve().parents[1]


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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", type=Path,
                        default=ROOT / "unitree_mujoco/unitree_robots/go2/scene.xml")
    parser.add_argument("--duration", type=positive_float, default=15.0)
    parser.add_argument("--dt", type=positive_float, default=0.005)
    parser.add_argument("--kp", type=positive_float, default=50.0)
    parser.add_argument("--kd", type=positive_float, default=3.5)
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
    key = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "home")
    if key < 0:
        raise ValueError("Go2 home keyframe is missing")
    mujoco.mj_resetDataKeyframe(model, data, key)
    mujoco.mj_forward(model, data)
    q_ref = data.qpos[qadr].copy()
    lower, upper = model.actuator_ctrlrange[act].T
    args.csv.parent.mkdir(parents=True, exist_ok=True)
    header = ["sim_time_s", "base_z_m", "roll_rad", "pitch_rad", "yaw_rad", "kp_Nm_rad", "kd_Nm_s_rad"]
    header += [f"{joint}_{quantity}" for quantity in
               ("q_rad", "dq_rad_s", "q_ref_rad", "tau_requested_Nm", "tau_cmd_Nm")
               for joint in JOINTS]
    if args.viewer:
        import mujoco.viewer
    n = math.ceil(args.duration / args.dt)
    steps, saturated, status = 0, 0, "COMPLETE"
    print(f"SIMULATION ONLY | dt={args.dt:g} s | Kp={args.kp:g} | Kd={args.kd:g}")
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
                requested, torque = joint_pd(q, dq, q_ref, args.kp, args.kd, lower, upper)
                data.ctrl[act] = torque
                writer.writerow([data.time, z, *rpy, args.kp, args.kd, *q, *dq, *q_ref, *requested, *torque])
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
