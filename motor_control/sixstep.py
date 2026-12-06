"""BLDC six-step (120-degree) commutation from Hall states, from scratch.

A three-phase brushless DC machine is driven by energising one phase high and
one phase low while the third floats; the pair is switched every 60 electrical
degrees as the Hall sensors change.  This module holds the commutation table

===========  =====  ====  ========
Hall state   high   low   floating
===========  =====  ====  ========
1            a      b     c
2            a      c     b
3            b      c     a
4            b      a     c
5            c      a     b
6            c      b     a
===========  =====  ====  ========

Phases are numbered ``0 = a``, ``1 = b``, ``2 = c``.  Hall states are encoded
from the three sensor bits as ``a + 2*b + 4*c``, of which ``1..6`` are valid.
Only the Python standard library is used.
"""

from __future__ import annotations

__all__ = [
    "PHASE_NAMES",
    "HALL_SEQUENCE",
    "COMMUTATION",
    "hall_state",
    "commutation",
    "phase_voltages",
    "six_step_sequence",
    "next_hall",
]

#: Names of the three phases in index order.
PHASE_NAMES = ("a", "b", "c")

#: The six valid Hall states in Gray-code order (each step flips one bit).
HALL_SEQUENCE = (1, 3, 2, 6, 4, 5)

#: Commutation table: state -> (high phase, low phase, floating phase).
COMMUTATION = {
    1: (0, 1, 2),
    2: (0, 2, 1),
    3: (1, 2, 0),
    4: (1, 0, 2),
    5: (2, 0, 1),
    6: (2, 1, 0),
}


def hall_state(hall_a, hall_b, hall_c):
    """Return the Hall state ``a + 2*b + 4*c`` for the three sensor bits."""
    return (1 if hall_a else 0) + 2 * (1 if hall_b else 0) + 4 * (1 if hall_c else 0)


def commutation(hall):
    """Return the commutation entry for ``hall`` as a dict.

    Keys are ``hall``, ``high``, ``low``, ``floating`` (phase indices) and the
    matching ``high_name``, ``low_name``, ``floating_name`` strings.
    """
    try:
        high, low, floating = COMMUTATION[hall]
    except KeyError:
        raise ValueError(
            "invalid Hall state %r (valid: %s)"
            % (hall, ", ".join(str(h) for h in HALL_SEQUENCE))
        )
    return {
        "hall": hall,
        "high": high,
        "low": low,
        "floating": floating,
        "high_name": PHASE_NAMES[high],
        "low_name": PHASE_NAMES[low],
        "floating_name": PHASE_NAMES[floating],
    }


def phase_voltages(hall, vdc):
    """Return ``(va, vb, vc)`` with ``+Vdc/2`` high, ``-Vdc/2`` low, ``0`` float."""
    entry = commutation(hall)
    voltages = [0.0, 0.0, 0.0]
    voltages[entry["high"]] = 0.5 * vdc
    voltages[entry["low"]] = -0.5 * vdc
    return tuple(voltages)


def six_step_sequence():
    """Return the commutation entries in forward electrical order."""
    return [commutation(hall) for hall in HALL_SEQUENCE]


def next_hall(hall, direction=1):
    """Return the next Hall state; ``direction=-1`` steps backwards."""
    try:
        index = HALL_SEQUENCE.index(hall)
    except ValueError:
        raise ValueError(
            "invalid Hall state %r (valid: %s)"
            % (hall, ", ".join(str(h) for h in HALL_SEQUENCE))
        )
    step = 1 if direction >= 0 else -1
    return HALL_SEQUENCE[(index + step) % len(HALL_SEQUENCE)]
