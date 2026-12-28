import unittest

try:
    import mujoco  # noqa: F401
except ImportError:
    raise unittest.SkipTest("MuJoCo not installed")

from experiments.push_limit import limit, passed_above, search, standing_again


def fake(fails):
    """A run function whose result depends only on the force."""
    return lambda force: run(fall=fails(force))


def run(fall=False, tilt=0.0, height=0.0):
    return {"status": "fall" if fall else "tilt_recovered", "final_roll_deg": 0.0,
            "final_pitch_deg": tilt, "final_height_error_mm": height}


class TestPushLimit(unittest.TestCase):
    def test_limit_is_refined_to_5_N(self):
        self.assertEqual(limit(search(fake(lambda f: f > 87))), (85, 90))

    def test_no_failure_up_to_the_maximum(self):
        self.assertEqual(limit(search(fake(lambda f: False), max_force=100)), (100, None))

    def test_failure_at_the_first_force(self):
        self.assertEqual(limit(search(fake(lambda f: f > 7))), (5, 10))

    def test_push_survived_above_a_failure_is_reported(self):
        rows = search(fake(lambda f: 95 <= f <= 105))
        self.assertEqual(limit(rows), (90, 95))
        self.assertEqual(passed_above(rows), [120, 140])

    def test_controller_stop_is_a_failure(self):
        rows = search(lambda f: {"status": "controller_stop"} if f > 40 else run())
        self.assertEqual(limit(rows), (40, 45))
        self.assertEqual(limit(rows, standing_again), (40, 45))

    def test_crouched_or_tilted_run_survives_but_is_not_standing(self):
        self.assertTrue(standing_again(run(tilt=-4.9, height=-29)))
        self.assertFalse(standing_again(run(tilt=-5.1)))
        self.assertFalse(standing_again(run(height=-31)))
        rows = search(lambda f: run(fall=f > 200, tilt=20.0 if f > 87 else 0.0))
        self.assertEqual(limit(rows), (200, 205))
        self.assertEqual(limit(rows, standing_again), (85, 90))


if __name__ == "__main__":
    unittest.main()
