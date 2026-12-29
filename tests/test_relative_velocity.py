"""Pure geometry/state tests plus optional MuJoCo finite-difference check."""
import unittest
from types import SimpleNamespace

import numpy as np

from controllers.relative_velocity import (foot_geometry_velocities,
                                           relative_horizontal_state)


class TestRelativeVelocity(unittest.TestCase):
    def test_stationary_feet(self):
        x = np.arange(12, dtype=float)
        y = relative_horizontal_state(x, np.zeros((4, 3)))
        np.testing.assert_array_equal(x, y)
        self.assertFalse(np.shares_memory(x, y))

    def test_uniform_translation_cancels(self):
        x = np.arange(12, dtype=float)
        v = np.tile([x[6], x[7], 20.], (4, 1))
        y = relative_horizontal_state(x, v)
        np.testing.assert_array_equal(y[6:8], [0, 0])
        np.testing.assert_array_equal(y[np.r_[:6, 8:12]], x[np.r_[:6, 8:12]])

    def test_arithmetic_mean_of_four(self):
        x = np.arange(12, dtype=float)
        v = np.array([[1, 2, 10], [2, 3, 11], [3, 4, 12], [4, 5, 13]])
        y = relative_horizontal_state(x, v)
        np.testing.assert_allclose(y[6:8], x[6:8]-[2.5, 3.5])
        np.testing.assert_array_equal(y[np.r_[:6, 8:12]], x[np.r_[:6, 8:12]])

    def test_reject_invalid(self):
        for v in (np.zeros((3, 3)), np.full((4, 3), np.nan)):
            with self.assertRaises(ValueError):
                relative_horizontal_state(np.zeros(12), v)

    def test_jacobian_projection_uses_geom_center(self):
        model = SimpleNamespace(nv=2, geom_bodyid=np.array([1, 2, 3, 4]))
        data = SimpleNamespace(qvel=np.array([2., 3.]),
                               geom_xpos=np.arange(12.).reshape(4, 3))
        calls = []

        def jac(m, d, jp, jr, point, body):
            calls.append((point.copy(), body))
            jp[:] = [[body, 0], [0, body], [1, 1]]
        v = foot_geometry_velocities(model, data, (0, 1, 2, 3), jac)
        np.testing.assert_allclose(v, [[2, 3, 5], [4, 6, 5], [6, 9, 5], [8, 12, 5]])
        for i, (point, body) in enumerate(calls):
            np.testing.assert_array_equal(point, data.geom_xpos[i])
            self.assertEqual(body, i+1)

    def test_mujoco_geom_velocity_matches_finite_difference(self):
        try:
            import mujoco
        except ImportError:
            self.skipTest("MuJoCo unavailable")
        xml = """<mujoco><worldbody><body><freejoint/>
            <geom pos=".2 .1 -.3" size=".03"/>
            <geom pos=".2 -.1 -.3" size=".03"/>
            <geom pos="-.2 .1 -.3" size=".03"/>
            <geom pos="-.2 -.1 -.3" size=".03"/>
            </body></worldbody></mujoco>"""
        m = mujoco.MjModel.from_xml_string(xml)
        d = mujoco.MjData(m)
        d.qvel[:] = [.2, -.1, .3, .4, -.5, .6]
        mujoco.mj_forward(m, d)
        v = foot_geometry_velocities(m, d, tuple(range(4)), mujoco.mj_jac)
        pos = d.geom_xpos.copy()
        eps = 1e-6
        mujoco.mj_integratePos(m, d.qpos, d.qvel, eps)
        mujoco.mj_forward(m, d)
        np.testing.assert_allclose((d.geom_xpos - pos)/eps, v, atol=1e-6)


if __name__ == "__main__":
    unittest.main()
