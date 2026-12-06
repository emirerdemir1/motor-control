"""Tests for :mod:`motor_control.svpwm`."""

from __future__ import annotations

import math
import unittest

from motor_control import svpwm

SQRT3 = math.sqrt(3.0)


class TestSector(unittest.TestCase):
    def test_mid_sector_angles(self):
        expected = {
            30.0: 1,
            90.0: 2,
            150.0: 3,
            210.0: 4,
            270.0: 5,
            330.0: 6,
        }
        for degrees, sector in expected.items():
            angle = math.radians(degrees)
            with self.subTest(degrees=degrees):
                self.assertEqual(
                    svpwm.sector(math.cos(angle), math.sin(angle)), sector
                )

    def test_axis_vectors(self):
        self.assertEqual(svpwm.sector(1.0, 0.0), 1)
        self.assertEqual(svpwm.sector(0.0, 1.0), 2)
        self.assertEqual(svpwm.sector(-1.0, 0.0), 4)
        self.assertEqual(svpwm.sector(0.0, -1.0), 5)


class TestModulation(unittest.TestCase):
    def test_unit_at_linear_limit(self):
        vdc = 24.0
        self.assertAlmostEqual(
            svpwm.modulation_index(0.0, vdc / SQRT3, vdc), 1.0, places=12
        )

    def test_zero_reference(self):
        self.assertAlmostEqual(svpwm.modulation_index(0.0, 0.0, 24.0), 0.0, places=12)

    def test_max_modulation_constant(self):
        self.assertAlmostEqual(svpwm.MAX_MODULATION, 1.0 / SQRT3, places=12)


class TestDwellTimes(unittest.TestCase):
    def test_vertex_aligns_with_first_vector(self):
        vdc = 24.0
        t1, t2, t0, sector = svpwm.dwell_times(2.0 * vdc / 3.0, 0.0, vdc)
        self.assertAlmostEqual(t1, 1.0, places=9)
        self.assertAlmostEqual(t2, 0.0, places=9)
        self.assertAlmostEqual(t0, 0.0, places=9)
        self.assertEqual(sector, 1)

    def test_times_sum_to_period(self):
        t1, t2, t0, _ = svpwm.dwell_times(3.0, 4.0, 24.0, ts=1.0)
        self.assertAlmostEqual(t1 + t2 + t0, 1.0, places=12)

    def test_overmodulation_is_clamped(self):
        t1, t2, t0, _ = svpwm.dwell_times(24.0, 0.0, 24.0, ts=1.0)
        self.assertLessEqual(t1 + t2, 1.0 + 1e-12)
        self.assertGreaterEqual(t0, -1e-12)

    def test_invalid_vdc(self):
        with self.assertRaises(ValueError):
            svpwm.dwell_times(1.0, 0.0, 0.0)


class TestDutyCycles(unittest.TestCase):
    def test_purely_q_axis(self):
        vdc = 24.0
        result = svpwm.duty_cycles(0.0, vdc / SQRT3, vdc)
        self.assertEqual(result["sector"], 2)
        self.assertAlmostEqual(result["da"], 0.5, places=9)
        self.assertAlmostEqual(result["db"], 1.0, places=9)
        self.assertAlmostEqual(result["dc"], 0.0, places=9)

    def test_along_alpha_axis(self):
        result = svpwm.duty_cycles(0.5, 0.0, 1.0)
        self.assertEqual(result["sector"], 1)
        self.assertAlmostEqual(result["da"], 0.875, places=9)
        self.assertAlmostEqual(result["db"], 0.125, places=9)
        self.assertAlmostEqual(result["dc"], 0.125, places=9)

    def test_zero_vector_is_half(self):
        result = svpwm.duty_cycles(0.0, 0.0, 24.0)
        self.assertAlmostEqual(result["da"], 0.5, places=12)
        self.assertAlmostEqual(result["db"], 0.5, places=12)
        self.assertAlmostEqual(result["dc"], 0.5, places=12)

    def test_duties_within_unit_interval(self):
        for step in range(0, 360, 7):
            angle = math.radians(step)
            result = svpwm.duty_cycles(
                8.0 * math.cos(angle), 8.0 * math.sin(angle), 24.0
            )
            for key in ("da", "db", "dc"):
                self.assertGreaterEqual(result[key], -1e-9)
                self.assertLessEqual(result[key], 1.0 + 1e-9)


class TestPhaseVoltages(unittest.TestCase):
    def test_pole_to_midpoint(self):
        va, vb, vc = svpwm.phase_voltages(1.0, 0.5, 0.0, 24.0)
        self.assertAlmostEqual(va, 12.0, places=12)
        self.assertAlmostEqual(vb, 0.0, places=12)
        self.assertAlmostEqual(vc, -12.0, places=12)


class TestActiveVectors(unittest.TestCase):
    def test_vectors(self):
        self.assertEqual(svpwm.ACTIVE_VECTORS[1], (1, 0, 0))
        self.assertEqual(svpwm.ACTIVE_VECTORS[2], (1, 1, 0))
        self.assertEqual(svpwm.ACTIVE_VECTORS[6], (1, 0, 1))


if __name__ == "__main__":
    unittest.main()
