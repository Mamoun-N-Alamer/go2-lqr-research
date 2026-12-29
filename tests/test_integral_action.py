import unittest

import numpy as np

from experiments.integral_action_study import (BASES, DEMO, DEV, GROUPS, LOADS, PUSHES, TIMES,
                                               choose, simulate, verdict)
from experiments.matched_dlqr_failure_study import frozen_gains
from simulation.integral_action import AXES, CAP, IntegralAction
from simulation.push_test import DT


class FakeController:
    """Constant state, no limits. Records the support wrench used in each command."""

    def __init__(self, error=(0.0, 0.0, 0.0)):
        self.K = np.hstack([np.diag([1., 1., 1000., 100., 200., 1.]), np.eye(6)])
        self.w0 = np.array([0., 0., 150., 0., 0., 0.])
        self.x = np.zeros(12)
        self.x[AXES] = error
        self.last_stance = np.ones(4, dtype=bool)
        self.constrained_steps = 0
        self.limited = self.clipped = False
        self.used = []

    def state(self):
        return self.x.copy()

    def command(self):
        self.used.append(self.w0.copy())
        self.constrained_steps += int(self.limited)
        return np.full(12, 2.0), np.full(12, 1.0 if self.clipped else 2.0)

    def diagnostics(self):
        return {"max_torque_fraction": 0.5}


class IntegralTests(unittest.TestCase):
    def test_low_body_gets_more_lift_and_support_is_restored(self):
        inner = FakeController((-0.01, 0.0, 0.0))
        controller = IntegralAction(inner, 2.0)
        for _ in range(101):
            controller.command()
        # 100 steps x 2 ms x 10 mm x Kp 1000 / Ti 2 s = 1 N of extra lift
        self.assertAlmostEqual(inner.used[-1][2], 151.0)
        self.assertEqual(inner.used[0][2], 150.0)
        np.testing.assert_array_equal(inner.w0, [0, 0, 150, 0, 0, 0])

    def test_only_height_roll_and_pitch_are_integrated(self):
        inner = FakeController((0.01, 0.02, 0.03))
        inner.x[[0, 1, 5, 6]] = 1.0
        controller = IntegralAction(inner, 1.0)
        for _ in range(3):
            controller.command()
        change = inner.used[-1] - inner.used[0]
        np.testing.assert_allclose(change[AXES], [-1000 * .01 * 2 * DT, -100 * .02 * 2 * DT,
                                                  -200 * .03 * 2 * DT])
        np.testing.assert_array_equal(change[[0, 1, 5]], 0)

    def test_sum_pauses_and_keeps_its_value(self):
        for change in (dict(last_stance=np.array([True, True, True, False])),
                       dict(limited=True), dict(clipped=True)):
            inner = FakeController((-0.01, 0.0, 0.0))
            controller = IntegralAction(inner, 1.0)
            for _ in range(5):
                controller.command()
            before = controller.error_sum.copy()
            vars(inner).update(change)
            for _ in range(4):
                controller.command()
            np.testing.assert_array_equal(controller.error_sum, before)
            self.assertEqual(controller.paused_steps, 4)

    def test_cap(self):
        inner = FakeController((-10.0, 10.0, -10.0))
        controller = IntegralAction(inner, 0.5)
        for _ in range(2000):
            controller.command()
        np.testing.assert_allclose(controller.integral_wrench(), CAP * [-1, 1, -1])
        self.assertGreater(controller.capped_steps, 0)

    def test_bad_values_are_rejected(self):
        for ti in (0, -1, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                IntegralAction(FakeController(), ti)


class StudyTests(unittest.TestCase):
    def test_declared_cases(self):
        self.assertEqual((len(LOADS), len(PUSHES), len(DEV)), (8, 55, 7))
        names = [c.name for c in (*LOADS, *PUSHES, *DEV, DEMO)]
        self.assertEqual(len(set(names)), len(names))

    def rows(self):
        return [dict(name=c.name, controller="v3", ti_s=ti, standing_again=True, survived=True,
                     final_height_error_mm=-10 * ti, final_roll_deg=0.0, final_pitch_deg=0.0)
                for c in DEV for ti in TIMES]

    def test_choice_prefers_standing_then_small_error(self):
        rows = self.rows()
        self.assertEqual(choose(rows, "v3")[0], 0.5)
        rows[0].update(standing_again=False, survived=False)  # Ti 0.5 s loses one case
        self.assertEqual(choose(rows, "v3")[0], 1.0)
        with self.assertRaises(ValueError):
            choose(rows[1:], "v3")

    def test_verdict_limits(self):
        rows = [dict(name=c.name, controller="v3", ti_s=ti, standing_again=True,
                     final_height_error_mm=1.0, final_roll_deg=0.0, final_pitch_deg=0.1)
                for c in (*LOADS, *PUSHES) for ti in (None, 1.0)]
        self.assertTrue(all(verdict(rows, "v3")[k] for k in ("loads", "each_group", "total")))
        lost = [r for r in rows if r["ti_s"] and r["name"].startswith("push_left_")]
        lost[0]["standing_again"] = False
        self.assertTrue(verdict(rows, "v3")["each_group"])
        lost[1]["standing_again"] = False
        result = verdict(rows, "v3")
        self.assertFalse(result["each_group"])
        self.assertTrue(result["total"])
        next(r for r in rows if r["name"] == "load_7kg" and r["ti_s"])["final_pitch_deg"] = 0.6
        self.assertFalse(verdict(rows, "v3")["loads"])
        self.assertEqual(set(result["lost_per_group"]), set(GROUPS))


class SimulationTests(unittest.TestCase):
    """Uses the 2 kg demo, which is in neither step of the study."""

    def test_load_error_shrinks_and_gains_stay(self):
        matrices, radii = frozen_gains()
        for base in BASES:
            before = matrices[BASES[base]].copy()
            plain = simulate(DEMO, base, None, matrices, radii, observe=2)
            fixed = simulate(DEMO, base, 0.5, matrices, radii, observe=2)
            # The sum overshoots by about 0.4 mm at 3 s, so check at 4 s.
            self.assertLess(plain["final_height_error_mm"], -2.0)
            self.assertLess(abs(fixed["final_height_error_mm"]), 0.2)
            self.assertAlmostEqual(fixed["integral_force_N"], 2 * 9.81, delta=1.0)
            np.testing.assert_array_equal(matrices[BASES[base]], before)

    def test_very_slow_integral_changes_almost_nothing(self):
        matrices, radii = frozen_gains()
        plain = simulate(DEMO, "v3", None, matrices, radii, observe=0.5)
        slow = simulate(DEMO, "v3", 1e9, matrices, radii, observe=0.5)
        self.assertAlmostEqual(plain["final_height_error_mm"], slow["final_height_error_mm"],
                               places=5)


if __name__ == "__main__":
    unittest.main()
