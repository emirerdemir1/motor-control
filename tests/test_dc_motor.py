"""Tests for :mod:`motor_control.dc_motor`."""

from __future__ import annotations

import unittest

from motor_control import dc_motor, simulate

PARAMS = dc_motor.DEFAULT_PARAMS


def _trapezoid(times, values):
    total = 0.0
    for index in range(len(times) - 1):
        total += 0.5 * (values[index] + values[index + 1]) * (
            times[index + 1] - times[index]
        )
    return total


class TestDerivs(unittest.TestCase):
    def test_at_rest_voltage_drives_current(self):
        di, dw = dc_motor.derivs((0.0, 0.0), 10.0, PARAMS)
        self.assertAlmostEqual(di, 10.0 / PARAMS["La"], places=12)
        self.assertAlmostEqual(dw, 0.0, places=12)

    def test_back_emf_opposes_current(self):
        di, _ = dc_motor.derivs((0.0, 100.0), 0.0, PARAMS)
        self.assertAlmostEqual(di, -PARAMS["Ke"] * 100.0 / PARAMS["La"], places=12)

    def test_torque_accelerates(self):
        _, dw = dc_motor.derivs((1.0, 0.0), 0.0, PARAMS)
        self.assertAlmostEqual(dw, PARAMS["Kt"] / PARAMS["J"], places=12)


class TestSteadyState(unittest.TestCase):
    def test_speed_with_zero_load(self):
        state = dc_motor.steady_state(24.0, PARAMS)
        expected = (PARAMS["Kt"] * 24.0 / PARAMS["Ra"]) / (
            PARAMS["Kt"] * PARAMS["Ke"] / PARAMS["Ra"] + PARAMS["b"]
        )
        self.assertAlmostEqual(state["speed"], expected, places=9)

    def test_speed_from_current_formula(self):
        speed = dc_motor.steady_state_speed(24.0, 1.2, PARAMS)
        self.assertAlmostEqual(
            speed, (24.0 - 1.2 * PARAMS["Ra"]) / PARAMS["Ke"], places=12
        )

    def test_steady_state_is_a_fixed_point(self):
        state = dc_motor.steady_state(24.0, PARAMS)
        di, dw = dc_motor.derivs((state["current"], state["speed"]), 24.0, PARAMS)
        self.assertAlmostEqual(di, 0.0, places=9)
        self.assertAlmostEqual(dw, 0.0, places=9)

    def test_zero_current_at_no_load_and_negligible_friction(self):
        params = dict(PARAMS)
        params["b"] = 0.0
        state = dc_motor.steady_state(24.0, params)
        self.assertAlmostEqual(state["current"], 0.0, places=9)
        self.assertAlmostEqual(state["speed"], 24.0 / params["Ke"], places=6)

    def test_torque_is_kt_times_current(self):
        state = dc_motor.steady_state(15.0, PARAMS, load_torque=0.05)
        self.assertAlmostEqual(
            state["torque"], PARAMS["Kt"] * state["current"], places=12
        )


class TestPowerHelpers(unittest.TestCase):
    def test_electrical_power(self):
        self.assertAlmostEqual(dc_motor.electrical_power(12.0, 2.0), 24.0, places=12)

    def test_copper_loss(self):
        self.assertAlmostEqual(dc_motor.copper_loss(3.0, 2.0), 18.0, places=12)

    def test_mechanical_power(self):
        self.assertAlmostEqual(dc_motor.mechanical_power(2.0, 5.0), 10.0, places=12)

    def test_stored_energy(self):
        energy = dc_motor.stored_energy((2.0, 10.0), PARAMS)
        expected = 0.5 * PARAMS["La"] * 4.0 + 0.5 * PARAMS["J"] * 100.0
        self.assertAlmostEqual(energy, expected, places=12)


class TestPIController(unittest.TestCase):
    def test_proportional_only(self):
        controller = dc_motor.PIController(2.0, 0.0)
        self.assertAlmostEqual(controller.update(10.0, 0.0, 0.1), 20.0, places=12)

    def test_integral_accumulates(self):
        controller = dc_motor.PIController(0.0, 1.0)
        self.assertAlmostEqual(controller.update(1.0, 0.0, 0.5), 0.5, places=12)
        self.assertAlmostEqual(controller.update(1.0, 0.0, 0.5), 1.0, places=12)

    def test_output_limit(self):
        controller = dc_motor.PIController(100.0, 0.0, output_limit=5.0)
        self.assertAlmostEqual(controller.update(1.0, 0.0, 0.1), 5.0, places=12)

    def test_integral_limit(self):
        controller = dc_motor.PIController(0.0, 1.0, integral_limit=2.0)
        controller.update(10.0, 0.0, 1.0)
        self.assertAlmostEqual(controller.integral, 2.0, places=12)
        self.assertAlmostEqual(controller.update(10.0, 0.0, 1.0), 2.0, places=12)

    def test_reset(self):
        controller = dc_motor.PIController(1.0, 1.0)
        controller.update(1.0, 0.0, 1.0)
        controller.reset()
        self.assertAlmostEqual(controller.integral, 0.0, places=12)


class TestEnergyConservation(unittest.TestCase):
    def test_dc_model_conserves_energy(self):
        params = dict(PARAMS)
        params["b"] = 0.0
        voltage = 12.0
        dt = 1e-4
        steps = 20000

        def deriv(t, state, inputs):
            return dc_motor.derivs(state, voltage, params, 0.0)

        def control(t, state):
            return voltage

        records = simulate.simulate(deriv, (0.0, 0.0), dt, steps, control)
        times = [record[0] for record in records]
        currents = [record[1][0] for record in records]
        input_power = [voltage * current for current in currents]
        copper = [params["Ra"] * current * current for current in currents]
        supplied = _trapezoid(times, input_power) - _trapezoid(times, copper)

        stored_start = dc_motor.stored_energy(records[0][1], params)
        stored_end = dc_motor.stored_energy(records[-1][1], params)
        self.assertAlmostEqual(stored_end - stored_start, supplied, places=6)


if __name__ == "__main__":
    unittest.main()
