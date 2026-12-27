import unittest
try:
    import mujoco
except ImportError:
    raise unittest.SkipTest("MuJoCo not installed")

from simulation.pd_standing import SCENE
from models.go2_params import GO2_XML
if not SCENE.exists() or not GO2_XML.exists():
    raise unittest.SkipTest("Unitree Go2 model checkout required")
from simulation.lqr_standing import WrenchLQR
from simulation.push_test import push, load_model


class TestLQRStanding(unittest.TestCase):
    def test_standing(self):
        r = push(load_model(), False, "left", 0, controller_factory=WrenchLQR)
        self.assertFalse(r["failed"])
        self.assertLess(r["peak_deg"], .2)
        self.assertLess(r["max_torque_fraction"], 1.00001)
        self.assertLess(r["lqr_radius"], 1.)

    def test_left_push(self):
        r = push(load_model(), False, "left", 60, controller_factory=WrenchLQR)
        self.assertFalse(r["failed"])
        self.assertLess(r["peak_deg"], 1.)
        self.assertLess(r["max_torque_fraction"], 1.00001)

    def test_left_push_delayed(self):
        r = push(load_model(), False, "left", 60, delay=.01,
                 controller_factory=WrenchLQR)
        self.assertFalse(r["failed"])
        self.assertLess(r["peak_deg"], 1.)
        self.assertLess(r["max_torque_fraction"], 1.00001)
