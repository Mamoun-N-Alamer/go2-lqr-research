"""Synthetic dynamics checks of numerical local torque/audit machinery."""
import unittest

import numpy as np
try:
    import mujoco
except ImportError:
    raise unittest.SkipTest("MuJoCo not installed")

from models.local_torque_delay_audit import augmented_map, finite_differences, perturb, state_delta


class TestLocalTorqueDelayAudit(unittest.TestCase):
    def test_delay_buffer_index(self):
        A,B,C = np.array([[.9]]),np.array([[.1]]),np.array([[-2.]])
        np.testing.assert_allclose(augmented_map(A,B,C,0), [[.7]])
        np.testing.assert_allclose(augmented_map(A,B,C,1), [[.9,.1],[-2.,0.]])
        np.testing.assert_allclose(augmented_map(A,B,C,2)@[3.,4.,5.], [3.2,-6.,4.])

    def test_quaternion_tangent_difference(self):
        m = mujoco.MjModel.from_xml_string(
            '<mujoco><worldbody><body><freejoint/><geom size=".1"/></body></worldbody></mujoco>')
        d = mujoco.MjData(m)
        for j in range(2*m.nv):
            a = perturb(m,d,j,1e-5)
            expected = np.zeros(2*m.nv); expected[j] = 1e-5
            np.testing.assert_allclose(state_delta(m,d,a),expected,atol=1e-12)
        np.testing.assert_array_equal(d.qvel,np.zeros(m.nv))

    def test_actual_one_step_double_integrator_and_policy(self):
        # One unit mass, slide motor with no gravity/damping, semi-implicit Euler.
        model = mujoco.MjModel.from_xml_string('''<mujoco><option timestep=".002" gravity="0 0 0"
          integrator="Euler"/><worldbody><body><joint name="j" type="slide" axis="1 0 0"/>
          <geom size=".1" mass="1"/></body></worldbody><actuator><motor joint="j"/></actuator></mujoco>''')
        d = mujoco.MjData(model)
        dt = model.opt.timestep
        command = lambda s: (np.array([-3*s.qpos[0]-2*s.qvel[0]]),())
        A,B,C,diag = finite_differences(model,d,np.array([0]),np.zeros(1),command,1e-5)
        np.testing.assert_allclose(A,[[1,dt],[0,1]],atol=1e-10)
        np.testing.assert_allclose(B,[[dt**2],[dt]],atol=1e-10)
        np.testing.assert_allclose(C,[[-3,-2]],atol=1e-10)
        self.assertEqual(diag["plant_signature_changes"],0)
        self.assertEqual(diag["policy_signature_changes"],0)


if __name__ == "__main__":
    unittest.main()
