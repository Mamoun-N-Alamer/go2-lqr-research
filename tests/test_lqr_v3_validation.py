"""Validation protocol checks, including real MuJoCo toy-scene contacts."""
import unittest
from unittest.mock import patch

import numpy as np
try:
    import mujoco
except ImportError:
    raise unittest.SkipTest("MuJoCo not installed")

from experiments import lqr_v3_validation as study
from experiments import lqr_v2_axis_study as axis
from simulation.push_test import foot_contact_friction, motor_utilization


def contact_scene():
    # The geometry is just a tiny contact test fixture, not a Go2 simulation.
    return mujoco.MjModel.from_xml_string("""
    <mujoco>
      <worldbody>
        <geom name="floor" type="plane" size="2 2 .1" friction="1 .02 .003"/>
        <body pos="0 0 .09">
          <freejoint/>
          <geom name="FR" type="sphere" size=".1" pos=".2 -.2 0" mass="1"/>
          <geom name="FL" type="sphere" size=".1" pos=".2 .2 0" mass="1" priority="1"/>
          <geom name="RR" type="sphere" size=".1" pos="-.2 -.2 0" mass="1"/>
          <geom name="RL" type="sphere" size=".1" pos="-.2 .2 0" mass="1"/>
        </body>
      </worldbody>
      <contact><pair geom1="floor" geom2="FR" friction=".9 .8 .01 .001 .002"/></contact>
    </mujoco>
    """)


def sample(time_s, peak, count, low=None, high=None):
    return dict(time_s=time_s, applied_max_torque_fraction=peak,
                applied_motors_ge_99pct=count, foot_contact_mu_min=low,
                foot_contact_mu_max=high)


class TestV3Validation(unittest.TestCase):
    def test_frozen_profiles(self):
        self.assertEqual(study.PROFILES[:4], axis.PROFILES[:4])
        self.assertEqual(study.PROFILES[-1].force_scales, axis.PROFILES[-1].force_scales)
        self.assertEqual(study.PROFILES[-1].force_scales, (1., 1., 4.))

    def test_new_unique_protocols(self):
        def key(c):
            return (c.direction, c.force_N, c.delay_ms, c.payload_kg, c.payload_x_m,
                    getattr(c, "friction_mu", None))
        self.assertEqual(len(study.CASES), 26)
        self.assertEqual(len({key(c) for c in study.CASES}), 26)
        self.assertTrue({key(c) for c in study.CASES}.isdisjoint({key(c) for c in axis.CASES}))
        self.assertTrue(all(c.delay_ms % 2 == 0 for c in study.CASES))
        self.assertEqual(len(study.CASES) * len(study.PROFILES), 130)

    def test_real_contact_friction_override(self):
        for override in (False, True):
            model = contact_scene()
            geom_before, pair_before = model.geom_friction.copy(), model.pair_friction.copy()
            if override:
                model.opt.enableflags |= int(mujoco.mjtEnableBit.mjENBL_OVERRIDE)
            study.set_actual_friction(model, .25)
            data = mujoco.MjData(model)
            mujoco.mj_forward(model, data)
            self.assertGreater(data.ncon, 0)
            np.testing.assert_allclose(foot_contact_friction(model, data), [.25, .25])
            np.testing.assert_array_equal(model.geom_friction[:, 1:], geom_before[:, 1:])
            np.testing.assert_array_equal(model.pair_friction[:, 2:], pair_before[:, 2:])

    def test_vendor_unchanged(self):
        model = contact_scene()
        before = model.geom_friction.copy(), model.pair_friction.copy(), model.opt.o_friction.copy()
        study.set_actual_friction(model, None)
        for a, b in zip(before, (model.geom_friction, model.pair_friction, model.opt.o_friction)):
            np.testing.assert_array_equal(a, b)
        for bad in (0., float("nan"), -.1):
            with self.assertRaises(ValueError):
                study.set_actual_friction(model, bad)

    def test_motor_limits_by_direction(self):
        tau = np.array([-10., 20., 0., -15.])
        np.testing.assert_allclose(motor_utilization(tau, [-20, -30, -5, -15],
                                                    [40, 40, 20, 20]), [.5, .5, 0., 1.])
        with self.assertRaises(ValueError):
            motor_utilization([1.], [0.], [1.])

    def test_common_trace_metrics(self):
        st = study.TraceStats()
        st.add(sample(0., 1., 2, .25, .25))
        st.add(sample(.002, .5, 0, .25, .25))
        st.add(sample(.004, .99, 1))
        result = st.metrics(.25)
        self.assertEqual(result["applied_peak_fraction_all"], 1.)
        self.assertEqual(result["applied_peak_fraction_postpush"], .99)
        self.assertEqual(result["applied_near_limit_motor_samples"], 1)
        self.assertEqual(result["applied_postpush_samples"], 2)
        self.assertEqual(result["friction_check"], "verified")
        st.add(sample(.006, .2, 0, .25, .4))
        self.assertEqual(st.metrics(.25)["friction_check"], "mismatch")
        self.assertEqual(study.TraceStats().metrics(.25)["friction_check"], "no_contacts_observed")

    def test_completed_and_failed_rows(self):
        case, profile = study.CASES[0], study.PROFILES[-1]
        result = dict(fell=False, completed=True, rattling=False, recovery_s=0.,
                      prepush_base_z_m=.288, peak_deg=.2, final_roll_deg=0.,
                      final_pitch_deg=0., final_height_error_mm=-8., observed_time_s=4.,
                      effort=480.)
        def run(*args, **kwargs):
            kwargs["trace"](sample(.002, .75, 0, .4, .4))
            return result
        with patch.object(study, "load_model"), patch.object(study, "push", side_effect=run):
            row = study.run_case(case, profile, .4)
            self.assertTrue(row["standing_again"])
            self.assertAlmostEqual(row["rms_torque_Nm"], np.sqrt(10))
            result.update(fell=True, completed=False, observed_time_s=.1)
            row = study.run_case(case, profile, .4)
            self.assertEqual(row["status"], "fall")
            self.assertFalse(row["standing_again"])
            self.assertNotIn("rms_torque_Nm", row)

    def test_friction_mismatch_not_controller_success(self):
        case = next(c for c in study.CASES if c.friction_mu == .25)
        result = dict(fell=False, completed=True, rattling=False, recovery_s=0.,
                      prepush_base_z_m=.28, peak_deg=.2, final_roll_deg=0.,
                      final_pitch_deg=0., final_height_error_mm=-8., observed_time_s=4.,
                      effort=480.)
        def run(*args, **kwargs):
            kwargs["trace"](sample(.002, .7, 0, .4, .4))
            return result
        with patch.object(study, "load_model", side_effect=lambda *args: contact_scene()), \
                patch.object(study, "push", side_effect=run):
            row = study.run_case(case, study.PROFILES[-1], .4)
        self.assertFalse(row["protocol_valid"])
        self.assertEqual(row["status"], "friction_unverified")
        self.assertEqual(row["simulation_status"], "tilt_recovered")
        self.assertFalse(row["standing_again"])

    def test_controller_stop_is_preserved(self):
        with patch.object(study, "load_model"), patch.object(study, "push",
                side_effect=RuntimeError("solver")):
            row = study.run_case(study.CASES[0], study.PROFILES[-1], .4)
        self.assertEqual(row["status"], "controller_stop")
        self.assertFalse(row["standing_again"])
        self.assertFalse(row["survived"])


if __name__ == "__main__":
    unittest.main()
