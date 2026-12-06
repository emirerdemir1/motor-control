"""Tests for :mod:`motor_control.pmsm`."""

from __future__ import annotations

import math
import unittest

from motor_control import pmsm, simulate

PARAMS = pmsm.DEFAULT_PARAMS


class TestTorque(unittest.TestCase):
    def test_surface_machine_torque(self):
        self.assertAlmostEqual(
            pmsm.torque(0.0, 2.0, PARAMS), 1.5 * 4 * 0.05 * 2.0, places=12
        )

    def test_zero_iq_gives_zero_torque(self):
        self.assertAlmostEqual(pmsm.torque(3.0, 0.0, PARAMS), 0.0, places=12)

    def test_reluctance_term(self):
        params = {
            "lambda_m": 0.05,
            "p": 2,
            "Ld": 0.01,
            "Lq": 0.02,
            "Rs": 0.5,
            "J": 1e-4,
            "b": 0.0,
        }
        expected = 1.5 * 2 * (0.05 * 2.0 + (0.01 - 0.02) * 1.0 * 2.0)
        self.assertAlmostEqual(pmsm.torque(1.0, 2.0, params), expected, places=12)

    def test_pole_pairs_override(self):
        self.assertAlmostEqual(
            pmsm.torque(0.0, 1.0, PARAMS, pole_pairs=8),
            1.5 * 8 * 0.05 * 1.0,
            places=12,
        )


class TestKinematics(unittest.TestCase):
    def test_electrical_speed(self):
        self.assertAlmostEqual(pmsm.electrical_speed(100.0, PARAMS), 400.0, places=12)

    def test_electrical_angle_wraps(self):
        self.assertAlmostEqual(pmsm.electrical_angle(math.pi / 2.0, PARAMS), 0.0,
                               places=9)

    def test_electrical_angle_value(self):
        self.assertAlmostEqual(pmsm.electrical_angle(0.25, PARAMS), 1.0, places=12)


class TestDerivs(unittest.TestCase):
    def test_at_rest(self):
        did, diq, dw = pmsm.derivs((0.0, 0.0, 0.0), 0.0, 0.0, PARAMS)
        self.assertAlmostEqual(did, 0.0, places=12)
        self.assertAlmostEqual(diq, 0.0, places=12)
        self.assertAlmostEqual(dw, 0.0, places=12)

    def test_d_axis_voltage(self):
        did, _, _ = pmsm.derivs((0.0, 0.0, 0.0), 1.0, 0.0, PARAMS)
        self.assertAlmostEqual(did, 1.0 / PARAMS["Ld"], places=9)

    def test_q_axis_back_emf(self):
        # With zero speed there is no back-EMF, so vq drives diq directly.
        _, diq, _ = pmsm.derivs((0.0, 0.0, 0.0), 0.0, 1.0, PARAMS)
        self.assertAlmostEqual(diq, 1.0 / PARAMS["Lq"], places=9)

    def test_current_produces_torque(self):
        _, _, dw = pmsm.derivs((0.0, 2.0, 0.0), 0.0, 0.0, PARAMS)
        self.assertAlmostEqual(dw, pmsm.torque(0.0, 2.0, PARAMS) / PARAMS["J"],
                               places=9)


class TestFieldOrientedController(unittest.TestCase):
    def test_current_loop_proportional_response(self):
        controller = pmsm.FieldOrientedController(
            PARAMS, kp_current=2.0, ki_current=0.0
        )
        vd, vq = controller.current_control(0.0, 3.0, 0.0, 0.0, 1e-4)
        self.assertAlmostEqual(vd, 0.0, places=12)
        self.assertAlmostEqual(vq, 6.0, places=12)

    def test_speed_loop_proportional_response(self):
        controller = pmsm.FieldOrientedController(
            PARAMS, kp_speed=0.1, ki_speed=0.0
        )
        self.assertAlmostEqual(
            controller.speed_control(50.0, 0.0, 1e-4), 5.0, places=12
        )

    def test_reset(self):
        controller = pmsm.FieldOrientedController(PARAMS)
        controller.current_control(0.0, 1.0, 0.0, 0.0, 1e-3)
        controller.reset()
        self.assertAlmostEqual(controller.d_controller.integral, 0.0, places=12)
        self.assertAlmostEqual(controller.q_controller.integral, 0.0, places=12)


class TestFocSimulation(unittest.TestCase):
    def test_foc_steady_state_torque(self):
        params = dict(PARAMS)
        params["b"] = 0.3
        controller = pmsm.FieldOrientedController(
            params, voltage_limit=100.0, current_limit=10.0
        )
        records = simulate.run_foc(
            params, 0.0, 1e-4, 4000, controller=controller, iq_ref=2.0
        )
        id_current, iq_current, speed = records[-1][1]
        self.assertAlmostEqual(id_current, 0.0, places=4)
        self.assertAlmostEqual(iq_current, 2.0, places=4)
        self.assertAlmostEqual(
            pmsm.torque(id_current, iq_current, params),
            1.5 * params["p"] * params["lambda_m"] * 2.0,
            places=4,
        )


if __name__ == "__main__":
    unittest.main()
