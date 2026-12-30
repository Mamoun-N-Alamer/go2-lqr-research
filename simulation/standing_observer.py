"""MuJoCo sensor-based Kalman filter in shadow mode, NEVER used for feedback."""
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from controllers.standing_kalman import MEAS_STD, StandingKalman
from simulation.read_lowstate import JOINTS, quaternion_to_rpy


class ShadowObserver:
    """Keep exact-state controller unchanged; log a separate estimate.

    Uses named simulated quaternion, gyro and motor sensors. The nominal
    planned wrench is a proxy for the applied wrench; no torque delay here.
    """
    def __init__(self, controller, A, B, C, seed=42):
        self.controller = controller
        self.filter = StandingKalman(A, B, C)
        self.rng = np.random.default_rng(seed)
        self.support = controller.w0.copy()
        self.previous_u = None
        mujoco.mj_forward(controller.model, controller.data)
        self.qref = self.read_joints("pos")
        self.samples = []

    def __getattr__(self, name):
        if name == "controller":
            raise AttributeError(name)
        return getattr(self.controller, name)

    def read_joints(self, kind):
        return np.array([self.data.sensor(f"{j}_{kind}").data[0] for j in JOINTS])

    def command(self):
        inner = self.controller
        mujoco.mj_forward(inner.model, inner.data)
        q = inner.data.sensor("imu_quat").data.copy()
        gyro = inner.data.sensor("imu_gyro").data.copy()
        rpy = np.array(quaternion_to_rpy(q))
        # Site gyro is in local IMU axes; C assumes world angular velocity.
        y = np.r_[rpy, Rotation.from_quat(q[[1, 2, 3, 0]]).apply(gyro),
                  self.read_joints("pos")-self.qref, self.read_joints("vel")]
        y += self.rng.normal(0., MEAS_STD)
        if self.previous_u is not None:
            self.filter.predict(self.previous_u)
        estimate = self.filter.correct(y)
        truth = inner.state()  # evaluation only, never used in the filter
        requested, torque = inner.command()
        self.previous_u = inner.last_achieved_wrench - self.support
        self.samples.append((float(inner.data.time), truth.copy(), estimate.copy(),
                             y.copy(), int(np.sum(inner.last_stance))))
        return requested, torque
