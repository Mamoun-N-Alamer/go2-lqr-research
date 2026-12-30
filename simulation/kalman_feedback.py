"""MuJoCo only: estimate the body state and optionally use it for DLQI feedback.

The contact selection, force allocation, geometry, joint biases and swing
control still use the original simulator implementation. This is not a
sensor-only whole-body controller and contains no hardware communication.
"""
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from controllers.estimated_feedback import EstimatePort, KalmanFeedbackLoop
from simulation.dlqi_standing import WrenchLQI
from simulation.lqr_v2 import VERSION_2, WrenchLQR2
from simulation.read_lowstate import JOINTS, quaternion_to_rpy


class EstimatedWrenchLQR2(WrenchLQR2):
    """Keep state() for evaluation; estimated feedback has an explicit port."""
    def __init__(self, model, data, port):
        self.port = port
        super().__init__(model, data, VERSION_2, stance_only_bounds=True)

    def feedback_state(self):
        return self.port.read()


class StandingSensors:
    """Same nominal-heading measurement convention as the existing shadow filter."""
    def __init__(self, model, data):
        self.model, self.data = model, data
        mujoco.mj_forward(model, data)
        self.q_ref = self.read_joints("pos")

    def read_joints(self, kind):
        return np.array([self.data.sensor(f"{joint}_{kind}").data[0]
                         for joint in JOINTS])

    def read(self):
        mujoco.mj_forward(self.model, self.data)
        q = self.data.sensor("imu_quat").data.copy()  # w,x,y,z
        gyro = self.data.sensor("imu_gyro").data.copy()
        rpy = quaternion_to_rpy(q)
        world_gyro = Rotation.from_quat(q[[1, 2, 3, 0]]).apply(gyro)
        return np.r_[rpy, world_gyro,
                     self.read_joints("pos") - self.q_ref,
                     self.read_joints("vel")]


def build_feedback(model, data, A, B, C, dt, design, *, estimated, noise_scale, seed):
    """Same DLQI gains and stance-motor bounds in both experimental arms."""
    if not np.isclose(model.opt.timestep, dt, rtol=0., atol=1e-12):
        raise ValueError("simulation step does not match Kalman model")
    port = EstimatePort() if estimated else None
    base = (EstimatedWrenchLQR2(model, data, port) if estimated else
            WrenchLQR2(model, data, VERSION_2, stance_only_bounds=True))
    lqi = WrenchLQI(base, design, dt)
    sensors = StandingSensors(model, data)
    return KalmanFeedbackLoop(lqi, A, B, C, sensors.read, port=port,
                              seed=seed, noise_scale=noise_scale)
