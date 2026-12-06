"""Tests for :mod:`motor_control.simulate`."""

from __future__ import annotations

import math
import unittest

from motor_control import dc_motor, pmsm, simulate


class TestRk4(unittest.TestCase):
    def test_exponential_growth(self):
        def deriv(t, state, inputs):
            return (state[0],)

        state = (1.0,)
        dt = 0.01
        for _ in range(100):
            state = simulate.rk4_step(deriv, 0.0, state, dt, None)
        self.assertAlmostEqual(state[0], math.e, places=6)

    def test_constant_derivative_is_exact(self):
        def deriv(t, state, inputs):
            return (1.0,)

        state = (0.0,)
        dt = 0.1
        for _ in range(10):
            state = simulate.rk4_step(deriv, 0.0, state, dt, None)
        self.assertAlmostEqual(state[0], 1.0, places=12)

    def test_harmonic_oscillator_energy(self):
        def deriv(t, state, inputs):
            return (state[1], -state[0])

        state = (1.0, 0.0)
        dt = 0.01
        for _ in range(1000):
            state = simulate.rk4_step(deriv, 0.0, state, dt, None)
        energy = 0.5 * state[1] ** 2 + 0.5 * state[0] ** 2
        self.assertAlmostEqual(energy, 0.5, places=6)


class TestSimulate(unittest.TestCase):
    def test_record_count(self):
        def deriv(t, state, inputs):
            return (0.0,)

        records = simulate.simulate(deriv, (0.0,), 0.1, 5, lambda t, y: None)
        self.assertEqual(len(records), 6)

    def test_zero_steps(self):
        def deriv(t, state, inputs):
            return (1.0,)

        records = simulate.simulate(deriv, (2.0,), 0.1, 0, lambda t, y: None)
        self.assertEqual(len(records), 1)
        self.assertEqual(records[0][1], (2.0,))

    def test_input_is_held(self):
        captured = []

        def deriv(t, state, inputs):
            captured.append(inputs)
            return (inputs,)

        simulate.simulate(deriv, (0.0,), 0.1, 3, lambda t, y: 2.0)
        self.assertTrue(all(value == 2.0 for value in captured))

    def test_time_progresses(self):
        def deriv(t, state, inputs):
            return (0.0,)

        records = simulate.simulate(deriv, (0.0,), 0.25, 4, lambda t, y: None)
        self.assertAlmostEqual(records[-1][0], 1.0, places=12)

    def test_negative_steps_raise(self):
        with self.assertRaises(ValueError):
            simulate.simulate(lambda t, y, u: (0.0,), (0.0,), 0.1, -1,
                              lambda t, y: None)


class TestRunDc(unittest.TestCase):
    def test_speed_reaches_reference(self):
        records = simulate.run_dc(
            dc_motor.DEFAULT_PARAMS, 100.0, 0.001, 6000, kp=0.1, ki=0.1
        )
        self.assertAlmostEqual(records[-1][1][1], 100.0, delta=2.0)

    def test_record_count(self):
        records = simulate.run_dc(dc_motor.DEFAULT_PARAMS, 100.0, 0.001, 500)
        self.assertEqual(len(records), 501)


class TestRunFoc(unittest.TestCase):
    def test_d_axis_current_regulates_to_zero(self):
        records = simulate.run_foc(pmsm.DEFAULT_PARAMS, 80.0, 1e-4, 6000)
        self.assertAlmostEqual(records[-1][1][0], 0.0, places=3)

    def test_speed_reaches_reference(self):
        records = simulate.run_foc(
            pmsm.DEFAULT_PARAMS, 80.0, 1e-4, 8000, load_torque=0.02
        )
        self.assertAlmostEqual(records[-1][1][2], 80.0, delta=1.0)

    def test_current_reference_is_held(self):
        params = dict(pmsm.DEFAULT_PARAMS)
        params["b"] = 0.3
        controller = pmsm.FieldOrientedController(params, voltage_limit=100.0)
        records = simulate.run_foc(
            params, 0.0, 1e-4, 4000, controller=controller, iq_ref=3.0
        )
        self.assertAlmostEqual(records[-1][1][1], 3.0, places=3)
        self.assertEqual(records[-1][2][2], 3.0)


if __name__ == "__main__":
    unittest.main()
