"""Tests for :mod:`motor_control.plot`."""

from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

from motor_control import plot


class TestHelpers(unittest.TestCase):
    def test_escape(self):
        self.assertEqual(plot.escape("a<b>&c"), "a&lt;b&gt;&amp;c")

    def test_render_svg_dimensions(self):
        svg = plot.render_svg(320, 240, "<text>x</text>")
        self.assertIn('width="320"', svg)
        self.assertIn('height="240"', svg)
        self.assertTrue(svg.startswith("<?xml"))

    def test_save_svg(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "x.svg"
            plot.save_svg(path, "<svg/>")
            self.assertEqual(path.read_text(encoding="utf-8"), "<svg/>")


class TestLinePlot(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.out = Path(self._tmp.name)

    def tearDown(self):
        self._tmp.cleanup()

    def test_returns_svg(self):
        svg = plot.line_plot([("a", [0, 1, 2], [0, 1, 4])])
        self.assertIn("<svg", svg)
        self.assertIn("<polyline", svg)

    def test_writes_file(self):
        path = self.out / "plot.svg"
        plot.line_plot([("a", [0, 1], [0, 1])], path=path)
        self.assertTrue(path.exists())
        self.assertIn("<svg", path.read_text(encoding="utf-8"))

    def test_series_colors_cycle(self):
        svg = plot.line_plot([("a", [0, 1], [0, 1]), ("b", [0, 1], [1, 0])])
        self.assertIn(plot.COLORS[0], svg)
        self.assertIn(plot.COLORS[1], svg)

    def test_dict_series(self):
        svg = plot.line_plot([{"label": "s", "x": [0, 1], "y": [1, 2]}])
        self.assertIn("s", svg)

    def test_title_and_labels(self):
        svg = plot.line_plot(
            [("a", [0, 1], [0, 1])], title="Speed", xlabel="t", ylabel="w"
        )
        self.assertIn("Speed", svg)
        self.assertIn("t", svg)

    def test_empty_series_raises(self):
        with self.assertRaises(ValueError):
            plot.line_plot([])

    def test_constant_series_does_not_crash(self):
        svg = plot.line_plot([("a", [0, 1, 2], [5, 5, 5])])
        self.assertIn("<polyline", svg)

    def test_x_range_override(self):
        svg = plot.line_plot([("a", [0, 1], [0, 1])], x_range=(0.0, 10.0))
        self.assertIn("10", svg)


class TestPlotWaveforms(unittest.TestCase):
    def test_writes(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "w.svg"
            svg = plot.plot_waveforms(path, [("iq", [0, 1], [0, 1])],
                                      title="dq")
            self.assertTrue(path.exists())
            self.assertIn("<svg", svg)


if __name__ == "__main__":
    unittest.main()
