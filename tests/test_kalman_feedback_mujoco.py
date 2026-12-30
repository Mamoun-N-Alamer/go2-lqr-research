"""Optional live-model smoke test; skips cleanly without MuJoCo/vendor files."""
import importlib.util
import unittest

import numpy as np


@unittest.skipUnless(importlib.util.find_spec("mujoco"), "MuJoCo not installed")
class TestKalmanFeedbackMuJoCo(unittest.TestCase):
    def test_estimate_drives_real_wrench_and_integrator(self):
        import mujoco
        from controllers.dlqi import bounded_integral, design
        from experiments.lqi_kalman_study import flat_floor, verify_model
        from models.go2_params import GO2_XML
        from simulation.kalman_feedback import build_feedback
        from simulation.pd_standing import SCENE, get_layout, set_standing_pose
        from simulation.push_test import load_model

        if not (SCENE.is_file() and GO2_XML.is_file()):
            self.skipTest("pinned vendor Go2 model not installed")
        A, B, C, dt, _ = verify_model()
        d = design(A, B, dt)
        for estimated in (False, True):
            with self.subTest(estimated=estimated):
                model = load_model()
                flat_floor(model)
                data = mujoco.MjData(model)
                act, _, _, base = get_layout(mujoco, model)
                set_standing_pose(mujoco, model, data, base)
                loop = build_feedback(model, data, A, B, C, dt, d, estimated=estimated,
                                      noise_scale=1., seed=42)
                for _ in range(10):
                    before = loop.constrained_steps
                    req, applied = loop.command()
                    sample = loop.samples[-1]
                    source = sample["estimate"] if estimated else sample["truth"]
                    np.testing.assert_allclose(sample["feedback"], source)
                    np.testing.assert_allclose(loop.last_desired_wrench,
                        loop.support - d.Kx @ source - d.Ki @ sample["xi_before"],
                        atol=1e-9, rtol=1e-9)
                    if (sample["contacts"] == 4 and loop.constrained_steps == before
                            and np.array_equal(req, applied)):
                        expected, _ = bounded_integral(sample["xi_before"], source, d.Ki, dt)
                    else:
                        expected = sample["xi_before"]
                    np.testing.assert_allclose(sample["xi_after"], expected, atol=1e-12)
                    self.assertTrue(np.isfinite(applied).all())
                    data.ctrl[act] = applied
                    mujoco.mj_step(model, data)


if __name__ == "__main__":
    unittest.main()
