"""Dependency-free SVG plots of speed, current and dq waveforms, from scratch.

Everything here emits SVG text with the Python standard library only.  The
entry point :func:`line_plot` draws one or more ``(x, y)`` series with axes,
ticks, a title, axis labels and an optional legend.  :func:`plot_waveforms` is a
thin convenience wrapper that names the axes for motor waveforms.

Only the Python standard library is used.
"""

from __future__ import annotations

__all__ = [
    "COLORS",
    "escape",
    "render_svg",
    "save_svg",
    "line_plot",
    "plot_waveforms",
]

#: Default series colours, cycled in order.
COLORS = [
    "#2563eb",
    "#dc2626",
    "#16a34a",
    "#9333ea",
    "#ea580c",
    "#0891b2",
    "#4b5563",
]


def escape(text):
    """Return ``text`` with XML special characters escaped."""
    return (
        str(text)
        .replace("&", "&amp;")
        .replace("<", "&lt;")
        .replace(">", "&gt;")
        .replace('"', "&quot;")
        .replace("'", "&apos;")
    )


def render_svg(width, height, body, background="#ffffff"):
    """Wrap ``body`` markup in a complete SVG document string."""
    return (
        '<?xml version="1.0" encoding="UTF-8"?>\n'
        '<svg xmlns="http://www.w3.org/2000/svg" width="%d" height="%d" '
        'viewBox="0 0 %d %d">\n'
        '<rect x="0" y="0" width="%d" height="%d" fill="%s"/>\n'
        "%s\n</svg>\n"
        % (width, height, width, height, width, height, background, body)
    )


def save_svg(path, content):
    """Write ``content`` to ``path`` as UTF-8 text and return ``path``."""
    with open(path, "w", encoding="utf-8") as handle:
        handle.write(content)
    return path


def _format_number(value):
    if value == 0:
        return "0"
    magnitude = abs(value)
    if magnitude >= 1000.0 or magnitude < 1e-3:
        return "%.1e" % value
    return "%g" % round(value, 4)


def _normalise_series(series):
    normalised = []
    for index, item in enumerate(series):
        if isinstance(item, dict):
            label = item.get("label", "series %d" % index)
            xs = list(item["x"])
            ys = list(item["y"])
            color = item.get("color", COLORS[index % len(COLORS)])
        else:
            label, xs, ys = item
            color = COLORS[index % len(COLORS)]
        normalised.append((label, list(xs), list(ys), color))
    return normalised


def line_plot(
    series,
    path=None,
    width=760,
    height=440,
    title="",
    xlabel="",
    ylabel="",
    x_range=None,
    y_range=None,
    legend=True,
):
    """Build an SVG line plot and optionally write it to ``path``.

    ``series`` is a list of ``{"label", "x", "y", "color"}`` dicts or
    ``(label, xs, ys)`` tuples.  ``x_range`` / ``y_range`` are optional
    ``(lo, hi)`` overrides.  Returns the SVG string.
    """
    data = _normalise_series(series)
    if not data:
        raise ValueError("line_plot needs at least one series")

    all_x = [x for _, xs, _, _ in data for x in xs]
    all_y = [y for _, _, ys, _ in data for y in ys]
    if not all_x or not all_y:
        raise ValueError("line_plot series must be non-empty")

    if x_range is not None:
        x_min, x_max = x_range
    else:
        x_min, x_max = min(all_x), max(all_x)
    if y_range is not None:
        y_min, y_max = y_range
    else:
        y_min, y_max = min(all_y), max(all_y)
    if x_max == x_min:
        x_min, x_max = x_min - 1.0, x_max + 1.0
    if y_max == y_min:
        y_min, y_max = y_min - 1.0, y_max + 1.0

    left, right, top, bottom = 74.0, 24.0, 46.0, 58.0
    plot_w = width - left - right
    plot_h = height - top - bottom

    def px(x):
        return left + (x - x_min) / (x_max - x_min) * plot_w

    def py(y):
        return top + (y_max - y) / (y_max - y_min) * plot_h

    parts = [
        '<rect x="%g" y="%g" width="%g" height="%g" fill="#ffffff" '
        'stroke="#d1d5db" stroke-width="1"/>' % (left, top, plot_w, plot_h)
    ]

    ticks = 5
    for index in range(ticks + 1):
        fraction = index / ticks
        gx = left + fraction * plot_w
        gy = top + fraction * plot_h
        parts.append(
            '<line x1="%g" y1="%g" x2="%g" y2="%g" stroke="#e5e7eb" '
            'stroke-width="1"/>' % (gx, top, gx, top + plot_h)
        )
        parts.append(
            '<line x1="%g" y1="%g" x2="%g" y2="%g" stroke="#e5e7eb" '
            'stroke-width="1"/>' % (left, gy, left + plot_w, gy)
        )
        parts.append(
            '<text x="%g" y="%g" font-family="monospace" font-size="11" '
            'text-anchor="middle" fill="#374151">%s</text>'
            % (gx, top + plot_h + 18, _format_number(x_min + fraction * (x_max - x_min)))
        )
        parts.append(
            '<text x="%g" y="%g" font-family="monospace" font-size="11" '
            'text-anchor="end" fill="#374151">%s</text>'
            % (left - 8, gy + 4, _format_number(y_max - fraction * (y_max - y_min)))
        )

    for label, xs, ys, color in data:
        points = " ".join("%g,%g" % (px(x), py(y)) for x, y in zip(xs, ys))
        parts.append(
            '<polyline fill="none" stroke="%s" stroke-width="1.8" points="%s"/>'
            % (color, points)
        )

    if title:
        parts.append(
            '<text x="%g" y="%g" font-family="sans-serif" font-size="16" '
            'font-weight="bold" text-anchor="middle" fill="#111827">%s</text>'
            % (width / 2.0, 24, escape(title))
        )
    if xlabel:
        parts.append(
            '<text x="%g" y="%g" font-family="sans-serif" font-size="12" '
            'text-anchor="middle" fill="#374151">%s</text>'
            % (left + plot_w / 2.0, height - 14, escape(xlabel))
        )
    if ylabel:
        parts.append(
            '<text x="%g" y="%g" font-family="sans-serif" font-size="12" '
            'text-anchor="middle" fill="#374151" '
            'transform="rotate(-90 %g %g)">%s</text>'
            % (16, top + plot_h / 2.0, 16, top + plot_h / 2.0, escape(ylabel))
        )

    if legend and len(data) > 1:
        for index, (label, _, _, color) in enumerate(data):
            ly = top + 4 + index * 16
            lx = left + plot_w - 150
            parts.append(
                '<line x1="%g" y1="%g" x2="%g" y2="%g" stroke="%s" '
                'stroke-width="2"/>' % (lx, ly, lx + 20, ly, color)
            )
            parts.append(
                '<text x="%g" y="%g" font-family="monospace" font-size="11" '
                'fill="#374151">%s</text>' % (lx + 26, ly + 4, escape(label))
            )

    svg = render_svg(width, height, "\n".join(parts))
    if path is not None:
        save_svg(path, svg)
    return svg


def plot_waveforms(path, series, title="", xlabel="time (s)", ylabel="", **options):
    """Save a motor-waveform line plot to ``path`` and return the SVG string."""
    return line_plot(
        series,
        path=path,
        title=title,
        xlabel=xlabel,
        ylabel=ylabel,
        **options
    )
