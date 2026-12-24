import math
import unittest
from types import SimpleNamespace

from simulation.read_lowstate import (
    JOINTS, csv_header, csv_row, extract_sample, quaternion_to_rpy
)


def fake_message():
    motors = [SimpleNamespace(q=i * 0.1, dq=i * 0.2, tau_est=i * 0.3)
              for i in range(20)]
    return SimpleNamespace(
        motor_state=motors,
        imu_state=SimpleNamespace(
            quaternion=[1, 0, 0, 0], gyroscope=[0, 0, 0], accelerometer=[0, 0, 9.81]
        ),
    )


class TelemetryTests(unittest.TestCase):
    def test_identity(self):
        self.assertEqual(quaternion_to_rpy([1, 0, 0, 0]), (0, 0, 0))

    def test_yaw_and_normalization(self):
        result = quaternion_to_rpy([2**0.5, 0, 0, 2**0.5])
        self.assertAlmostEqual(result[2], math.pi / 2)
        self.assertAlmostEqual(result[0], 0)

    def test_roll_and_pitch(self):
        c = math.cos(math.pi / 8)
        s = math.sin(math.pi / 8)
        self.assertAlmostEqual(quaternion_to_rpy([c, s, 0, 0])[0], math.pi / 4)
        self.assertAlmostEqual(quaternion_to_rpy([c, 0, s, 0])[1], math.pi / 4)

    def test_invalid_quaternions(self):
        for invalid in ([0, 0, 0, 0], [1, 0, 0], [math.nan, 0, 0, 0]):
            with self.subTest(invalid=invalid):
                with self.assertRaises(ValueError):
                    quaternion_to_rpy(invalid)

    def test_extract_and_csv(self):
        sample = extract_sample(fake_message())
        self.assertEqual(len(sample["q"]), 12)
        self.assertAlmostEqual(sample["q"][-1], 1.1)
        self.assertEqual(JOINTS[0], "FR_hip")
        self.assertEqual(JOINTS[11], "RL_calf")
        self.assertEqual(len(csv_header()), 50)
        self.assertEqual(len(csv_row(0.0, sample)), len(csv_header()))

    def test_missing_motors(self):
        msg = fake_message()
        msg.motor_state = msg.motor_state[:11]
        with self.assertRaises(ValueError):
            extract_sample(msg)

    def test_nonfinite_joint_values(self):
        msg = fake_message()
        msg.motor_state[0].q = math.inf
        with self.assertRaises(ValueError):
            extract_sample(msg)


if __name__ == "__main__":
    unittest.main()
