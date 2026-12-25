"""Linear state-space model of the Go2 standing on four fixed point feet.

State (12):  x = [dp, dtheta, dv, domega], deviations from level standing.
    p is the body-fixed point that coincides with the CoM at the nominal pose;
    theta is roll, pitch, yaw. World frame: x forward, y left, z up. SI units.
Input, as deviations from equilibrium:
    "wrench" (6):  commanded force and moment about the current point p.
    "forces" (12): commanded foot forces, FR, FL, RR, RL, world frame.
    Joint torques are tau = h_j - J_j^T f, i.e. leg gravity is compensated.
Leg model:
    "rigid":   legs frozen to the body (plain single rigid body).
    "planted": legs move as fixed feet require, so M_eff = N^T M N.
Output (30): IMU roll/pitch/yaw, gyro, 12 joint angles, 12 joint velocities
    (motor order). The joint rows assume feet that do not slip. The IMU rows
    alone are C[:6]. The accelerometer is not included, so D = 0.

Neglected: joint friction and damping, actuator dynamics, delay, foot slip and
compliance. Friction, unilateral contact and torque limits are not enforced.
Values come from Unitree's simulator model, not from a physical robot.
"""

from dataclasses import dataclass

import mujoco
import numpy as np
from scipy.signal import cont2discrete

from models.go2_params import LEGS, load_params, nominal_state
from simulation.read_lowstate import JOINTS

SAMPLE_TIME = 0.002  # s, the command period in Unitree's Go2 stand example


@dataclass(frozen=True)
class StateSpace:
    A: np.ndarray
    B: np.ndarray
    C: np.ndarray
    D: np.ndarray

    def discretize(self, dt=SAMPLE_TIME):
        """Zero-order-hold discretization."""
        return StateSpace(*cont2discrete((self.A, self.B, self.C, self.D), dt)[:4])


def skew(r):
    """Matrix form of the cross product: skew(r) @ f == np.cross(r, f)."""
    x, y, z = r
    return np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])


def grasp_matrix(feet):
    """Map stacked foot forces (12) to the body wrench (6)."""
    return np.vstack([np.tile(np.eye(3), 4), np.hstack([skew(r) for r in feet])])


def mass_matrix(model, data):
    M = np.zeros((model.nv, model.nv))
    for i in range(model.nv):
        unit, column = np.zeros(model.nv), np.zeros(model.nv)
        unit[i] = 1
        mujoco.mj_mulM(model, data, column, unit)
        M[:, i] = column
    return M


def contact_jacobian(model, data, points):
    """Jacobian (12, nv) of the four world contact points, in LEGS order."""
    rows = []
    for leg, point in zip(LEGS, points):
        jac = np.zeros((3, model.nv))
        mujoco.mj_jac(model, data, jac, None, point, model.geom(leg).bodyid[0])
        rows.append(jac)
    return np.vstack(rows)


def planted_motion(model, data, params):
    """Map the motion of p (6) to all velocities (18) with the feet fixed."""
    J = contact_jacobian(model, data, params.com + params.feet)
    N = np.vstack([np.eye(6), -np.linalg.solve(J[:, 6:], J[:, :6])])
    to_base = np.eye(6)
    to_base[:3, 3:] = skew(params.com_from_base)
    return N @ to_base


def body_inertia(legs="planted"):
    """Return the 6x6 inertia at p and the 3x6 map from pose to CoM motion."""
    params = load_params()
    if legs == "rigid":
        inertia = np.zeros((6, 6))
        inertia[:3, :3] = params.mass * np.eye(3)
        inertia[3:, 3:] = params.inertia
        return inertia, np.eye(3, 6)
    if legs != "planted":
        raise ValueError(f"unknown leg model: {legs}")
    model, data = nominal_state()
    motion = planted_motion(model, data, params)
    jac_com = np.zeros((3, model.nv))
    mujoco.mj_jacSubtreeCom(model, data, jac_com, model.body("base_link").id)
    return motion.T @ mass_matrix(model, data) @ motion, jac_com @ motion


def standing_model(inputs="wrench", legs="planted"):
    """Return the continuous-time StateSpace at level standing."""
    params = load_params()
    inertia, com_map = body_inertia(legs)
    if inputs == "forces":
        # Fixed forces at fixed feet: the lever arm is the full CoM shift.
        lever, input_map = com_map, grasp_matrix(params.feet)
    elif inputs == "wrench":
        # The wrench moves with p: only the CoM shift relative to p remains.
        lever, input_map = com_map - np.eye(3, 6), np.eye(6)
    else:
        raise ValueError(f"unknown inputs: {inputs}")

    weight = np.array([0, 0, params.mass * params.gravity])
    pose_wrench = np.vstack([np.zeros((3, 6)), skew(weight) @ lever])

    A = np.zeros((12, 12))
    A[:6, 6:] = np.eye(6)
    A[6:, :6] = np.linalg.solve(inertia, pose_wrench)
    B = np.vstack([np.zeros_like(input_map), np.linalg.solve(inertia, input_map)])

    model, data = nominal_state()
    dofs = [model.jnt_dofadr[model.joint(f"{j}_joint").id] for j in JOINTS]
    joint_map = planted_motion(model, data, params)[dofs]
    C = np.zeros((30, 12))
    C[:3, 3:6] = np.eye(3)
    C[3:6, 9:] = np.eye(3)
    C[6:18, :6] = joint_map
    C[18:, 6:] = joint_map
    return StateSpace(A, B, C, np.zeros((30, B.shape[1])))


if __name__ == "__main__":
    np.set_printoptions(precision=4, suppress=True, linewidth=120)
    for legs in ("rigid", "planted"):
        for inputs in ("wrench", "forces"):
            system = standing_model(inputs, legs)
            print(f"\n=== legs: {legs}, inputs: {inputs} ===")
            print("A", system.A.shape, "B", system.B.shape,
                  "C", system.C.shape, "D", system.D.shape)
            print("acceleration per pose deviation, A[6:, :6]:\n", system.A[6:, :6])
            if inputs == "wrench":
                print("acceleration per unit wrench, B[6:]:\n", system.B[6:])
