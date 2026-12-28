"""Tests of LQR version 2, which is a test itself and can be removed with it."""
import unittest

import numpy as np

try:
    import mujoco
except ImportError:
    raise unittest.SkipTest("MuJoCo not installed")

from models.go2_params import GO2_XML
from simulation.pd_standing import SCENE
if not SCENE.exists() or not GO2_XML.exists():
    raise unittest.SkipTest("Unitree Go2 model checkout required")

from controllers.wrench_lqr import allocate_wrench, grasp_matrix
from experiments.lqr_v2 import run
from experiments.push_limit import standing_again
from simulation.lqr_v2 import VERSION_2, lqr2, plan_forces
from simulation.push_test import get_layout, load_model, set_standing_pose

FEET = np.array([[.2, -.14, -.27], [.2, .14, -.27], [-.2, -.14, -.27], [-.2, .14, -.27]])
WEIGHT = np.array([0., 0., 150., 0., 0., 0.])
REFERENCE = np.linalg.pinv(grasp_matrix(FEET)) @ WEIGHT
JACOBIAN = .1 * np.eye(12)
LIMIT = np.full(12, 20.)


def plan(wrench, stance):
    return plan_forces(np.asarray(wrench, float), FEET, JACOBIAN, np.zeros(12), -LIMIT, LIMIT,
                       .4, REFERENCE, np.array(stance), 1.0)[0]


class TestForcePlan(unittest.TestCase):
    def test_same_as_version_1_with_all_feet_down(self):
        for wrench in (WEIGHT, [150, 30, 150, 0, 0, 0]):
            old = allocate_wrench(wrench, FEET, JACOBIAN, np.zeros(12), -LIMIT, LIMIT, .4,
                                  REFERENCE)
            np.testing.assert_allclose(plan(wrench, [True] * 4).ravel(), old.forces, atol=1e-3)

    def test_lifted_feet_get_no_force(self):
        forces = plan(WEIGHT, [True, False, False, True])
        np.testing.assert_array_equal(forces[[1, 2]], 0)
        self.assertAlmostEqual(forces[:, 2].sum(), 150, delta=1)
        self.assertFalse(plan(WEIGHT, [False] * 4).any())


class TestLQRVersion2(unittest.TestCase):
    def controller(self, changes):
        model = load_model()
        data = mujoco.MjData(model)
        base = get_layout(mujoco, model)[3]
        set_standing_pose(mujoco, model, data, base)
        return lqr2(changes)(model, data), data, base

    def test_position_is_relative_to_the_feet(self):
        for changes, expected in ((("relative",), 0.0), (("contact",), 0.3)):
            controller, data, base = self.controller(changes)
            data.qpos[base] += 0.3
            mujoco.mj_forward(controller.model, data)
            self.assertAlmostEqual(controller.state()[0], expected)

    def test_feet_touch_the_ground_only_when_down(self):
        controller, data, base = self.controller(("contact",))
        mujoco.mj_forward(controller.model, data)
        self.assertTrue(controller.touching().all())
        data.qpos[base + 2] += 0.1
        mujoco.mj_forward(controller.model, data)
        self.assertFalse(controller.touching().any())

    def test_unknown_change_is_an_error(self):
        with self.assertRaises(ValueError):
            self.controller(("contacts",))

    def test_only_version_2_stands_again_after_a_strong_push(self):
        first, second = (run("", changes, (0., 0.), "forward", 10., 220)
                         for changes in ((), VERSION_2))
        self.assertFalse(standing_again(first))
        self.assertTrue(standing_again(second))


if __name__ == "__main__":
    unittest.main()
