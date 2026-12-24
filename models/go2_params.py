"""Go2 standing-model parameters, read from Unitree's MuJoCo model.

Source: unitree_mujoco checkout 1eb6642, go2.xml last changed in 4746f6bc.
These are simulation-model values, not measurements of a physical robot.

Nominal pose: `home` joint angles, level base, base raised so that the feet
just touch the floor z = 0. (The unmodified `home` keyframe has them below it.)
Units are SI. At the nominal pose, world and body axes are parallel.
Leg order is FR, FL, RR, RL; joint order is hip, thigh, calf within each leg.
"""

from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np

from simulation.read_lowstate import JOINTS

GO2_XML = (Path(__file__).resolve().parents[1]
           / "unitree_mujoco/unitree_robots/go2/go2.xml")
LEGS = ("FR", "FL", "RR", "RL")

# Signals with a counterpart in the real robot's LowState message.
ROBOT_SENSORS = tuple(
    f"{joint}_{kind}" for kind in ("pos", "vel", "torque") for joint in JOINTS
) + ("imu_quat", "imu_gyro", "imu_acc")
# Exact position and velocity of the IMU site (not of the CoM). Simulator only.
SIMULATOR_ONLY_SENSORS = ("frame_pos", "frame_vel")


@dataclass(frozen=True)
class Go2Params:
    mass: float                # kg
    gravity: float             # m/s^2, positive magnitude
    base_height: float         # m, base origin above the floor
    com: np.ndarray            # (3,) m, world position of the CoM
    com_from_base: np.ndarray  # (3,) m, CoM relative to the base origin
    inertia: np.ndarray        # (3, 3) kg m^2, about the CoM, legs frozen
    feet: np.ndarray           # (4, 3) m, contact points relative to the CoM
    foot_friction: float       # sliding friction coefficient
    joint_angles: np.ndarray   # (12,) rad
    torque_limits: np.ndarray  # (12, 2) N m, lower and upper


def nominal_state(xml_path=GO2_XML):
    """Return (model, data) at the nominal standing pose."""
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    data.qpos[:] = model.key("home").qpos
    mujoco.mj_forward(model, data)
    bottoms = [data.geom(leg).xpos[2] - model.geom(leg).size[0] for leg in LEGS]
    if np.ptp(bottoms) > 1e-6:
        raise ValueError(f"feet are not level at `home`: {bottoms}")
    data.qpos[2] -= np.mean(bottoms)
    mujoco.mj_forward(model, data)
    return model, data


def load_params(xml_path=GO2_XML):
    """Combine all links into one rigid body at the nominal pose."""
    model, data = nominal_state(xml_path)
    masses = model.body_mass
    mass = float(masses.sum())
    com = masses @ data.xipos / mass

    inertia = np.zeros((3, 3))
    for i in range(1, model.nbody):  # body 0 is the world
        rot = data.ximat[i].reshape(3, 3)
        r = data.xipos[i] - com
        inertia += rot @ np.diag(model.body_inertia[i]) @ rot.T
        inertia += masses[i] * (r @ r * np.eye(3) - np.outer(r, r))

    # Contact is at the bottom of each spherical foot, not at its centre.
    feet = np.array([
        data.geom(leg).xpos - [0, 0, model.geom(leg).size[0]] - com
        for leg in LEGS
    ])

    # Look joints up by name: qpos order (FL first) differs from motor order.
    joint_angles = np.array([
        data.qpos[model.jnt_qposadr[model.joint(f"{joint}_joint").id]]
        for joint in JOINTS
    ])
    torque_limits = np.array([
        model.actuator_ctrlrange[model.actuator(joint).id] for joint in JOINTS
    ])

    return Go2Params(
        mass=mass,
        gravity=float(-model.opt.gravity[2]),
        base_height=float(data.qpos[2]),
        com=com,
        com_from_base=com - data.qpos[:3],
        inertia=inertia,
        feet=feet,
        foot_friction=float(model.geom("FR").friction[0]),
        joint_angles=joint_angles,
        torque_limits=torque_limits,
    )


if __name__ == "__main__":
    np.set_printoptions(precision=6, suppress=True)
    for name, value in vars(load_params()).items():
        print(f"{name}:\n{value}" if np.ndim(value) == 2 else f"{name}: {value}")
