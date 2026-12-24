import unittest

try:
    import mujoco
except ImportError:
    raise unittest.SkipTest("MuJoCo is not installed")
import numpy as np

from simulation.pd_standing import (
    FEET, SCENE, get_layout, gravity_torques, set_standing_pose
)

from simulation.push_test import holding_torques, load_model, push

if not SCENE.exists():
    raise unittest.SkipTest("Go2 scene not found; set GO2_SCENE")


class TestPDStanding(unittest.TestCase):
    def setUp(self):
        self.model = mujoco.MjModel.from_xml_path(str(SCENE))
        self.data = mujoco.MjData(self.model)
        self.act, self.qadr, self.vadr, self.base = get_layout(mujoco, self.model)
        set_standing_pose(mujoco, self.model, self.data, self.base)

    def test_feet_start_on_the_floor(self):
        bottoms = [self.data.geom(f).xpos[2] - self.model.geom(f).size[0] for f in FEET]
        np.testing.assert_allclose(bottoms, 0, atol=1e-9)
        self.assertAlmostEqual(self.data.qpos[self.base + 2], 0.288373, places=5)

    def test_gravity_torques_match_standing_model_report(self):
        expected = [2.4797, 0.3931, 5.8749, -2.4797, 0.3931, 5.8749,
                    2.5138, 0.3927, 5.9341, -2.5138, 0.3927, 5.9341]
        torques = gravity_torques(mujoco, self.model, self.data, self.vadr)
        np.testing.assert_allclose(torques, expected, atol=1e-4)

    def test_gravity_torques_reject_a_moving_robot(self):
        self.data.qvel[0] = 0.1
        with self.assertRaises(ValueError):
            gravity_torques(mujoco, self.model, self.data, self.vadr)


class TestPush(unittest.TestCase):
    def test_payload_adds_mass_unknown_to_the_controller(self):
        added = load_model(5).body_mass.sum() - load_model().body_mass.sum()
        self.assertAlmostEqual(added, 5)
        self.assertAlmostEqual(holding_torques()[2], 5.8749, places=3)

    def test_small_push_is_survived_and_large_push_is_not(self):
        model = load_model()
        self.assertFalse(push(model, True, "left", 60)["failed"])
        self.assertTrue(push(model, True, "left", 400)["fell"])

    def test_rattling_is_a_failure(self):
        result = push(load_model(), True, "left", 60, kp=120, kd=8, delay=0.010)
        self.assertTrue(result["failed"])


if __name__ == "__main__":
    unittest.main()
