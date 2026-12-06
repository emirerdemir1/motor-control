"""Space-vector PWM for a two-level three-phase inverter, written from scratch.

The reference voltage vector ``(alpha, beta)`` is synthesised by time-averaging
the two active switching vectors that bound its sector and the zero vectors.
The six active vectors live 60 degrees apart::

    sector :   1      2      3      4      5      6
    vector : (100)  (110)  (010)  (011)  (001)  (101)

Within a sector the active-vector dwell times are::

    t1 = Ts * k * sin(60 deg - theta)
    t2 = Ts * k * sin(theta)
    t0 = Ts - t1 - t2

where ``k = sqrt(3) * |Vref| / Vdc`` is the modulation index and ``theta`` the
angle of the reference inside its sector.  The linear limit is ``k = 1``, i.e.
``|Vref| = Vdc / sqrt(3)``.

Only the Python standard library is used.
"""

from __future__ import annotations

import math

__all__ = [
    "ACTIVE_VECTORS",
    "MAX_MODULATION",
    "sector",
    "modulation_index",
    "dwell_times",
    "duty_cycles",
    "phase_voltages",
]

SQRT3 = math.sqrt(3.0)
THIRD_PI = math.pi / 3.0

#: Active switching vectors keyed by sector; each tuple holds the ``(a, b, c)``
#: switching bits (``1`` means the upper switch is on).
ACTIVE_VECTORS = {
    1: (1, 0, 0),
    2: (1, 1, 0),
    3: (0, 1, 0),
    4: (0, 1, 1),
    5: (0, 0, 1),
    6: (1, 0, 1),
}

#: Peak phase voltage in the linear range, ``1 / sqrt(3)`` of ``Vdc``.
MAX_MODULATION = 1.0 / SQRT3


def _angle(alpha, beta):
    angle = math.atan2(beta, alpha)
    return angle if angle >= 0.0 else angle + 2.0 * math.pi


def sector(alpha, beta):
    """Return the sector ``1..6`` that contains ``(alpha, beta)``.

    Sector 1 spans ``0 .. 60`` degrees, sector 2 ``60 .. 120``, and so on.
    """
    return int(_angle(alpha, beta) // THIRD_PI) % 6 + 1


def modulation_index(alpha, beta, vdc):
    """Return ``sqrt(3) * |Vref| / Vdc``; ``1`` at the linear limit."""
    if vdc <= 0.0:
        raise ValueError("vdc must be > 0, got %r" % vdc)
    return SQRT3 * math.hypot(alpha, beta) / vdc


def dwell_times(alpha, beta, vdc, ts=1.0):
    """Return ``(t1, t2, t0, sector_number)`` for the reference vector.

    ``t1`` and ``t2`` are the active-vector dwell times and ``t0`` the zero
    time, all in the units of ``ts``.  If the reference leaves the linear range
    the active times are scaled so that ``t1 + t2 = ts``.
    """
    if vdc <= 0.0:
        raise ValueError("vdc must be > 0, got %r" % vdc)
    number = sector(alpha, beta)
    theta = _angle(alpha, beta) - (number - 1) * THIRD_PI
    index = modulation_index(alpha, beta, vdc)
    t1 = ts * index * math.sin(THIRD_PI - theta)
    t2 = ts * index * math.sin(theta)
    if t1 + t2 > ts:
        scale = ts / (t1 + t2)
        t1 *= scale
        t2 *= scale
    return t1, t2, ts - t1 - t2, number


def duty_cycles(alpha, beta, vdc, ts=1.0):
    """Return the three phase duty cycles as a dict.

    Keys are ``sector``, ``t1``, ``t2``, ``t0`` and the duty cycles ``da``,
    ``db``, ``dc`` (fractions of the switching period).  The zero vectors are
    split equally, which gives the symmetric seven-segment pattern.
    """
    t1, t2, t0, number = dwell_times(alpha, beta, vdc, ts)
    lower = ACTIVE_VECTORS[number]
    upper = ACTIVE_VECTORS[number % 6 + 1]
    half_zero = 0.5 * t0
    duties = [
        (lower[index] * t1 + upper[index] * t2 + half_zero) / ts
        for index in range(3)
    ]
    return {
        "sector": number,
        "t1": t1,
        "t2": t2,
        "t0": t0,
        "da": duties[0],
        "db": duties[1],
        "dc": duties[2],
    }


def phase_voltages(da, db, dc, vdc):
    """Return the pole-to-midpoint voltages ``((da - 0.5) * Vdc, ...)``."""
    return (
        (da - 0.5) * vdc,
        (db - 0.5) * vdc,
        (dc - 0.5) * vdc,
    )
