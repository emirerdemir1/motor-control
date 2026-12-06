"""Tests for the :mod:`motor_control.cli` command line interface."""

from __future__ import annotations

import csv
import json
import tempfile
import unittest
from pathlib import Path

from motor_control.cli import main


class _TempOutMixin:
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.out = Path(self._tmp.name)

    def tearDown(self):
        self._tmp.cleanup()


class TestDcCommand(_TempOutMixin, unittest.TestCase):
    def test_creates_files(self):
        rc = main(["dc", "--steps", "200", "--out", str(self.out)])
        self.assertEqual(rc, 0)
        self.assertTrue((self.out / "dc.csv").exists())
        self.assertTrue((self.out / "dc_speed.svg").exists())
        self.assertTrue((self.out / "dc_current.svg").exists())
        self.assertTrue((self.out / "summary.json").exists())

    def test_csv_header_and_rows(self):
        main(["dc", "--steps", "200", "--out", str(self.out)])
        with (self.out / "dc.csv").open(newline="") as handle:
            rows = list(csv.reader(handle))
        self.assertEqual(
            rows[0], ["time", "speed", "current", "voltage", "torque"]
        )
        self.assertEqual(len(rows) - 1, 201)

    def test_summary_parses(self):
        main(["dc", "--steps", "200", "--out", str(self.out)])
        with (self.out / "summary.json").open() as handle:
            summary = json.load(handle)
        for key in ("speed_ref", "final_speed", "final_current", "rise_time_90"):
            self.assertIn(key, summary)

    def test_svg_is_wellformed(self):
        main(["dc", "--steps", "50", "--out", str(self.out)])
        text = (self.out / "dc_speed.svg").read_text(encoding="utf-8")
        self.assertTrue(text.startswith("<?xml"))


class TestFocCommand(_TempOutMixin, unittest.TestCase):
    def test_creates_files(self):
        rc = main(["foc", "--steps", "500", "--out", str(self.out)])
        self.assertEqual(rc, 0)
        self.assertTrue((self.out / "foc.csv").exists())
        self.assertTrue((self.out / "foc_speed.svg").exists())
        self.assertTrue((self.out / "foc_currents.svg").exists())
        self.assertTrue((self.out / "foc_voltages.svg").exists())

    def test_csv_header(self):
        main(["foc", "--steps", "200", "--out", str(self.out)])
        with (self.out / "foc.csv").open(newline="") as handle:
            rows = list(csv.reader(handle))
        self.assertEqual(
            rows[0], ["time", "id", "iq", "speed", "vd", "vq", "torque"]
        )

    def test_summary_keys(self):
        main(["foc", "--steps", "200", "--out", str(self.out)])
        with (self.out / "summary.json").open() as handle:
            summary = json.load(handle)
        self.assertIn("torque_constant", summary)
        self.assertAlmostEqual(summary["torque_constant"], 1.5 * 4 * 0.05, places=9)


class TestSvpwmCommand(_TempOutMixin, unittest.TestCase):
    def test_creates_files(self):
        rc = main(
            ["svpwm", "--valpha", "10", "--vbeta", "0", "--out", str(self.out)]
        )
        self.assertEqual(rc, 0)
        self.assertTrue((self.out / "svpwm.csv").exists())
        self.assertTrue((self.out / "svpwm_duty.svg").exists())

    def test_csv_header_and_rows(self):
        main(
            ["svpwm", "--valpha", "10", "--vbeta", "0", "--samples", "60",
             "--out", str(self.out)]
        )
        with (self.out / "svpwm.csv").open(newline="") as handle:
            rows = list(csv.reader(handle))
        self.assertEqual(rows[0][0], "angle")
        self.assertEqual(len(rows) - 1, 61)

    def test_summary_sector(self):
        main(
            ["svpwm", "--valpha", "0", "--vbeta", "10", "--vdc", "24",
             "--out", str(self.out)]
        )
        with (self.out / "summary.json").open() as handle:
            summary = json.load(handle)
        self.assertEqual(summary["sector"], 2)

    def test_zero_vector_duties_are_half(self):
        main(
            ["svpwm", "--valpha", "0", "--vbeta", "0", "--out", str(self.out)]
        )
        with (self.out / "summary.json").open() as handle:
            summary = json.load(handle)
        self.assertAlmostEqual(summary["da"], 0.5, places=9)
        self.assertAlmostEqual(summary["db"], 0.5, places=9)
        self.assertAlmostEqual(summary["dc"], 0.5, places=9)


class TestSixstepCommand(_TempOutMixin, unittest.TestCase):
    def test_creates_files(self):
        rc = main(["sixstep", "--out", str(self.out)])
        self.assertEqual(rc, 0)
        self.assertTrue((self.out / "sixstep.csv").exists())
        self.assertTrue((self.out / "sixstep_voltages.svg").exists())

    def test_csv_rows(self):
        main(["sixstep", "--out", str(self.out)])
        with (self.out / "sixstep.csv").open(newline="") as handle:
            rows = list(csv.reader(handle))
        self.assertEqual(rows[0], ["hall", "high", "low", "floating", "va", "vb", "vc"])
        self.assertEqual(len(rows) - 1, 6)

    def test_summary_table(self):
        main(["sixstep", "--out", str(self.out)])
        with (self.out / "summary.json").open() as handle:
            summary = json.load(handle)
        self.assertEqual(len(summary["table"]), 6)
        self.assertEqual(summary["table"][0]["hall"], 1)
        self.assertEqual(summary["table"][0]["high"], "a")


if __name__ == "__main__":
    unittest.main()
