"""Tests for :mod:`motor_control.transforms`."""

from __future__ import annotations

import math
import unittest

from motor_control.transforms import (
    SQRT3,
    TWO_THIRDS,
    abc_to_dq,
    clarke,
    clarke_inverse,
    dq_to_abc,
    park,
    park_inverse,
)


class TestClarke(unittest.TestCase):
    def test_balanced_gives_unit_alpha(self):
        alpha, beta, zero = clarke(1.0, -0.5, -0.5)
        self.assertAlmostEqual(alpha, 1.0, places=12)
        self.assertAlmostEqual(beta, 0.0, places=12)
        self.assertAlmostEqual(zero, 0.0, places=12)

    def test_phase_a_only(self):
        alpha, beta, zero = clarke(1.0, 0.0, 0.0)
        self.assertAlmostEqual(alpha, TWO_THIRDS, places=12)
        self.assertAlmostEqual(beta, 0.0, places=12)
        self.assertAlmostEqual(zero, 1.0 / 3.0, places=12)

    def test_phase_b_only(self):
        alpha, beta, zero = clarke(0.0, 1.0, 0.0)
        self.assertAlmostEqual(alpha, -1.0 / 3.0, places=12)
        self.assertAlmostEqual(beta, 1.0 / SQRT3, places=12)

    def test_amplitude_invariance(self):
        alpha, beta, _ = clarke(1.0, -0.5, -0.5)
        self.assertAlmostEqual(math.hypot(alpha, beta), 1.0, places=12)

    def test_zero_sequence(self):
        _, _, zero = clarke(1.0, 1.0, 1.0)
        self.assertAlmostEqual(zero, 1.0, places=12)

    def test_inverse_of_balanced(self):
        a, b, c = clarke_inverse(1.0, 0.0, 0.0)
        self.assertAlmostEqual(a, 1.0, places=12)
        self.assertAlmostEqual(b, -0.5, places=12)
        self.assertAlmostEqual(c, -0.5, places=12)

    def test_round_trip(self):
        original = (2.5, -1.2, 0.7)
        alpha, beta, zero = clarke(*original)
        recovered = clarke_inverse(alpha, beta, zero)
        for want, got in zip(original, recovered):
            self.assertAlmostEqual(want, got, places=12)


class TestPark(unittest.TestCase):
    def test_theta_zero_is_identity(self):
        d, q = park(1.0, 2.0, 0.0)
        self.assertAlmostEqual(d, 1.0, places=12)
        self.assertAlmostEqual(q, 2.0, places=12)

    def test_theta_ninety_alpha_maps_to_negative_q(self):
        d, q = park(1.0, 0.0, math.pi / 2.0)
        self.assertAlmostEqual(d, 0.0, places=12)
        self.assertAlmostEqual(q, -1.0, places=12)

    def test_theta_ninety_beta_maps_to_d(self):
        d, q = park(0.0, 1.0, math.pi / 2.0)
        self.assertAlmostEqual(d, 1.0, places=12)
        self.assertAlmostEqual(q, 0.0, places=12)

    def test_park_preserves_magnitude(self):
        d, q = park(3.0, 4.0, 0.7)
        self.assertAlmostEqual(math.hypot(d, q), 5.0, places=12)

    def test_park_inverse_round_trip(self):
        alpha, beta = 0.8, -1.4
        d, q = park(alpha, beta, 1.1)
        back = park_inverse(d, q, 1.1)
        self.assertAlmostEqual(back[0], alpha, places=12)
        self.assertAlmostEqual(back[1], beta, places=12)


class TestRoundTrip(unittest.TestCase):
    def test_dq_abc_round_trip(self):
        phases = (1.7, -0.9, 0.4)
        theta = 0.63
        d, q, zero = abc_to_dq(phases[0], phases[1], phases[2], theta)
        back = dq_to_abc(d, q, theta, zero)
        for want, got in zip(phases, back):
            self.assertAlmostEqual(want, got, places=12)

    def test_dq_zero_theta_matches_clarke(self):
        phases = (1.0, -0.5, -0.5)
        alpha, beta, _ = clarke(*phases)
        d, q, _ = abc_to_dq(phases[0], phases[1], phases[2], 0.0)
        self.assertAlmostEqual(d, alpha, places=12)
        self.assertAlmostEqual(q, beta, places=12)

    def test_inverse_park_at_ninety(self):
        alpha, beta = park_inverse(1.0, 0.0, math.pi / 2.0)
        self.assertAlmostEqual(alpha, 0.0, places=12)
        self.assertAlmostEqual(beta, 1.0, places=12)


if __name__ == "__main__":
    unittest.main()
