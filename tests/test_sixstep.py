"""Tests for :mod:`motor_control.sixstep`."""

from __future__ import annotations

import unittest

from motor_control import sixstep

EXPECTED = {
    1: ("a", "b", "c"),
    2: ("a", "c", "b"),
    3: ("b", "c", "a"),
    4: ("b", "a", "c"),
    5: ("c", "a", "b"),
    6: ("c", "b", "a"),
}


class TestHallState(unittest.TestCase):
    def test_single_phase_bits(self):
        self.assertEqual(sixstep.hall_state(1, 0, 0), 1)
        self.assertEqual(sixstep.hall_state(0, 1, 0), 2)
        self.assertEqual(sixstep.hall_state(0, 0, 1), 4)

    def test_two_bit_states(self):
        self.assertEqual(sixstep.hall_state(1, 1, 0), 3)
        self.assertEqual(sixstep.hall_state(1, 0, 1), 5)
        self.assertEqual(sixstep.hall_state(0, 1, 1), 6)

    def test_invalid_states(self):
        self.assertEqual(sixstep.hall_state(0, 0, 0), 0)
        self.assertEqual(sixstep.hall_state(1, 1, 1), 7)


class TestCommutationTable(unittest.TestCase):
    def test_each_hall_state(self):
        for hall, (high, low, floating) in EXPECTED.items():
            entry = sixstep.commutation(hall)
            with self.subTest(hall=hall):
                self.assertEqual(entry["high_name"], high)
                self.assertEqual(entry["low_name"], low)
                self.assertEqual(entry["floating_name"], floating)

    def test_phases_are_distinct(self):
        for hall in sixstep.HALL_SEQUENCE:
            entry = sixstep.commutation(hall)
            with self.subTest(hall=hall):
                self.assertEqual(
                    sorted([entry["high"], entry["low"], entry["floating"]]),
                    [0, 1, 2],
                )

    def test_invalid_hall_raises(self):
        with self.assertRaises(ValueError):
            sixstep.commutation(7)
        with self.assertRaises(ValueError):
            sixstep.commutation(0)


class TestPhaseVoltages(unittest.TestCase):
    def test_hall_one(self):
        va, vb, vc = sixstep.phase_voltages(1, 24.0)
        self.assertAlmostEqual(va, 12.0, places=12)
        self.assertAlmostEqual(vb, -12.0, places=12)
        self.assertAlmostEqual(vc, 0.0, places=12)

    def test_floating_phase_is_zero(self):
        for hall in sixstep.HALL_SEQUENCE:
            entry = sixstep.commutation(hall)
            voltages = sixstep.phase_voltages(hall, 24.0)
            with self.subTest(hall=hall):
                self.assertAlmostEqual(voltages[entry["floating"]], 0.0, places=12)


class TestSequencing(unittest.TestCase):
    def test_sequence_order(self):
        entries = sixstep.six_step_sequence()
        self.assertEqual([entry["hall"] for entry in entries], list(sixstep.HALL_SEQUENCE))

    def test_forward_cycle(self):
        self.assertEqual(sixstep.next_hall(1), 3)
        self.assertEqual(sixstep.next_hall(3), 2)
        self.assertEqual(sixstep.next_hall(2), 6)
        self.assertEqual(sixstep.next_hall(6), 4)

    def test_backward_cycle(self):
        self.assertEqual(sixstep.next_hall(1, direction=-1), 5)
        self.assertEqual(sixstep.next_hall(5, direction=-1), 4)

    def test_gray_code_adjacency(self):
        sequence = sixstep.HALL_SEQUENCE
        for index in range(len(sequence)):
            current = sequence[index]
            following = sequence[(index + 1) % len(sequence)]
            with self.subTest(current=current):
                differing = bin(current ^ following).count("1")
                self.assertEqual(differing, 1)

    def test_invalid_next_raises(self):
        with self.assertRaises(ValueError):
            sixstep.next_hall(0)


if __name__ == "__main__":
    unittest.main()
