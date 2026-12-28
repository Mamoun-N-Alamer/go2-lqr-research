import json
import unittest

try:
    import mujoco
except ImportError:
    raise unittest.SkipTest("MuJoCo is not installed")
import numpy as np

from models.go2_params import (
    GO2_XML, LEGS, ROBOT_SENSORS, SIMULATOR_ONLY_SENSORS, load_params,
    nominal_state
)
from models.export_matlab import DATA_FILE, matlab_data
from models.standing_model import (
    contact_jacobian, grasp_matrix, mass_matrix, standing_model
)
from simulation.read_lowstate import JOINTS

if not GO2_XML.exists():
    raise unittest.SkipTest("unitree_mujoco checkout is missing")


class ParameterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model, cls.data = nominal_state()
        cls.params = load_params()

    def test_reference_values(self):
        p = self.params
        self.assertAlmostEqual(p.mass, 15.206408, places=6)
        self.assertAlmostEqual(p.gravity, 9.81)
        self.assertAlmostEqual(p.base_height, 0.288373, places=5)
        self.assertAlmostEqual(p.foot_friction, 0.4)

    def test_com_matches_mujoco(self):
        np.testing.assert_allclose(
            self.params.com, self.data.subtree_com[0], atol=1e-9)

    def test_contact_points_are_on_floor(self):
        heights = self.params.com[2] + self.params.feet[:, 2]
        np.testing.assert_allclose(heights, 0, atol=1e-9)

    def test_leg_order(self):
        # FR, FL, RR, RL with x forward and y left.
        np.testing.assert_array_equal(
            np.sign(self.params.feet[:, :2]), [[1, -1], [1, 1], [-1, -1], [-1, 1]])

    def test_inertia_matches_mass_matrix(self):
        """MuJoCo's base block of M(q) is the same rigid body about the base."""
        nv = self.model.nv
        base = np.zeros((6, 6))
        for i in range(6):
            unit, column = np.zeros(nv), np.zeros(nv)
            unit[i] = 1
            mujoco.mj_mulM(self.model, self.data, column, unit)
            base[:, i] = column[:6]
        p, c = self.params, self.params.com_from_base
        about_base = p.inertia + p.mass * (c @ c * np.eye(3) - np.outer(c, c))
        np.testing.assert_allclose(base[:3, :3], p.mass * np.eye(3), atol=1e-9)
        np.testing.assert_allclose(base[3:, 3:], about_base, atol=1e-9)

    def test_torque_limits(self):
        upper = np.tile([23.7, 23.7, 45.43], 4)
        np.testing.assert_allclose(
            self.params.torque_limits, np.column_stack([-upper, upper]))

    def test_every_sensor_is_classified(self):
        names = [self.model.sensor(i).name for i in range(self.model.nsensor)]
        self.assertCountEqual(names, ROBOT_SENSORS + SIMULATOR_ONLY_SENSORS)


class StateSpaceTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model, cls.data = nominal_state()
        cls.params = p = load_params()
        cls.targets = p.com + p.feet
        cls.calves = [cls.model.geom(leg).bodyid[0] for leg in LEGS]
        cls.local = [
            cls.data.xmat[b].reshape(3, 3).T @ (point - cls.data.xpos[b])
            for b, point in zip(cls.calves, cls.targets)
        ]
        cls.weight = np.array([0, 0, p.mass * p.gravity, 0, 0, 0])
        cls.equilibrium = np.linalg.pinv(grasp_matrix(p.feet)) @ cls.weight

    def pinned_state(self, pose):
        """Move the body by `pose`; solve the joints so the feet stay put."""
        m, p = self.model, self.params
        d = mujoco.MjData(m)
        d.qpos[:] = self.data.qpos
        (cr, cp, cy), (sr, sp, sy) = np.cos(pose[3:]), np.sin(pose[3:])
        rot = (np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
               @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
               @ np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]]))
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, rot.flatten())
        offset = rot @ p.com_from_base
        d.qpos[:3] = p.com + pose[:3] - offset
        d.qpos[3:7] = quat
        for _ in range(10):  # move the joints until the feet are back in place
            mujoco.mj_forward(m, d)
            points = np.array([
                d.xpos[b] + d.xmat[b].reshape(3, 3) @ r
                for b, r in zip(self.calves, self.local)
            ])
            J = contact_jacobian(m, d, points)
            error = (self.targets - points).ravel()
            if np.abs(error).max() < 1e-13:
                break
            d.qpos[7:] += np.linalg.solve(J[:, 6:], error)
        self.assertLess(np.abs(error).max(), 1e-12)
        return d, J, rot, offset

    def full_acceleration(self, pose, forces):
        """Acceleration of p from the full 18-DOF model with pinned feet."""
        m = self.model
        d, J, rot, offset = self.pinned_state(pose)
        h = d.qfrc_bias.copy()
        applied = np.zeros(m.nv)
        applied[6:] = h[6:] - J[:, 6:].T @ forces
        kkt = np.block([[mass_matrix(m, d), -J.T], [J, np.zeros((12, 12))]])
        a = np.linalg.solve(kkt, np.concatenate([applied - h, np.zeros(12)]))
        angular = rot @ a[3:6]
        return np.concatenate([a[:3] + np.cross(angular, offset), angular])

    def test_equilibrium(self):
        a = self.full_acceleration(np.zeros(6), self.equilibrium)
        np.testing.assert_allclose(a, 0, atol=1e-8)

    def test_planted_model_matches_full_dynamics(self):
        """Compare A and B with finite differences of the 18-DOF model."""
        eps = 1e-5
        for inputs in ("forces", "wrench"):
            def acceleration(pose, u):
                if inputs == "forces":
                    return self.full_acceleration(pose, self.equilibrium + u)
                grasp = grasp_matrix(self.params.feet - pose[:3])
                return self.full_acceleration(
                    pose, np.linalg.pinv(grasp) @ (self.weight + u))

            system = standing_model(inputs, "planted")
            nu = system.B.shape[1]
            with self.subTest(inputs=inputs):
                A = np.column_stack([
                    (acceleration(e, np.zeros(nu)) - acceleration(-e, np.zeros(nu)))
                    / (2 * eps) for e in eps * np.eye(6)])
                B = np.column_stack([
                    (acceleration(np.zeros(6), e) - acceleration(np.zeros(6), -e))
                    / 2 for e in np.eye(nu)])
                np.testing.assert_allclose(system.A[6:, :6], A, atol=1e-3)
                np.testing.assert_allclose(system.B[6:], B, atol=1e-8)

    def test_output_matrix(self):
        """Compare the joint rows of C with the solved joint angles."""
        eps = 1e-5
        address = [self.model.jnt_qposadr[self.model.joint(f"{j}_joint").id]
                   for j in JOINTS]

        def angles(pose):
            return self.pinned_state(pose)[0].qpos[address]

        expected = np.column_stack([
            (angles(e) - angles(-e)) / (2 * eps) for e in eps * np.eye(6)])
        C = np.zeros((30, 12))
        C[:3, 3:6] = C[3:6, 9:] = np.eye(3)
        C[6:18, :6] = C[18:, 6:] = expected
        np.testing.assert_allclose(standing_model().C, C, atol=1e-6)

    def test_rigid_model_matches_hand_derivation(self):
        p = self.params
        wrench = standing_model("wrench", "rigid")
        np.testing.assert_allclose(wrench.A[6:, :6], 0, atol=1e-9)
        inverse = np.zeros((6, 6))
        inverse[:3, :3] = np.eye(3) / p.mass
        inverse[3:, 3:] = np.linalg.inv(p.inertia)
        np.testing.assert_allclose(wrench.B[6:], inverse, atol=1e-9)
        # Forces held fixed: moment = -dp x (m g z) = m g [-dy, dx, 0].
        moment = p.mass * p.gravity * np.array([[0, -1, 0], [1, 0, 0], [0, 0, 0]])
        forces = standing_model("forces", "rigid")
        np.testing.assert_allclose(
            forces.A[9:, :3], np.linalg.solve(p.inertia, moment), atol=1e-9)
        np.testing.assert_allclose(forces.A[6:9, :6], 0, atol=1e-9)
        np.testing.assert_allclose(forces.A[9:, 3:6], 0, atol=1e-9)

    def test_discrete_double_integrator(self):
        dt = 0.01
        system = standing_model("wrench", "rigid")
        discrete = system.discretize(dt)
        np.testing.assert_allclose(discrete.A, np.eye(12) + dt * system.A, atol=1e-12)
        np.testing.assert_allclose(discrete.B[:6], dt**2 / 2 * system.B[6:], atol=1e-12)
        np.testing.assert_allclose(discrete.B[6:], dt * system.B[6:], atol=1e-12)

    def test_matlab_data_is_current(self):
        """If this fails, run: python -m models.export_matlab"""
        stored = json.loads(DATA_FILE.read_text(encoding="utf-8"))
        current = matlab_data()
        self.assertEqual(stored.keys(), current.keys())
        for name, value in current.items():
            with self.subTest(name=name):
                np.testing.assert_allclose(stored[name], value, atol=1e-9)


if __name__ == "__main__":
    unittest.main()
