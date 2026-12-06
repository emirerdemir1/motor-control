"""Clarke and Park transforms, amplitude-invariant, written from scratch.

The Clarke transform maps three phase quantities ``(a, b, c)`` to the stationary
``(alpha, beta)`` frame plus a zero-sequence term::

    alpha = (2/3) * (a - b/2 - c/2)
    beta  = (b - c) / sqrt(3)
    zero  = (a + b + c) / 3

It is *amplitude-invariant*: a balanced set of peak amplitude ``A`` maps to an
``(alpha, beta)`` vector of the same length ``A``.  The Park transform then
rotates ``(alpha, beta)`` into the synchronous ``(d, q)`` frame at angle
``theta``::

    d =  alpha * cos(theta) + beta * sin(theta)
    q = -alpha * sin(theta) + beta * cos(theta)

All inverses are exact, so the ``abc -> dq -> abc`` round trip returns the
original phase quantities.  Only the Python standard library is used.
"""

from __future__ import annotations

import math

__all__ = [
    "TWO_THIRDS",
    "SQRT3",
    "clarke",
    "clarke_inverse",
    "park",
    "park_inverse",
    "abc_to_dq",
    "dq_to_abc",
]

TWO_THIRDS = 2.0 / 3.0
SQRT3 = math.sqrt(3.0)


def clarke(a, b, c):
    """Return the amplitude-invariant Clarke transform ``(alpha, beta, zero)``."""
    alpha = TWO_THIRDS * (a - 0.5 * b - 0.5 * c)
    beta = (b - c) / SQRT3
    zero = (a + b + c) / 3.0
    return alpha, beta, zero


def clarke_inverse(alpha, beta, zero=0.0):
    """Return ``(a, b, c)`` from ``(alpha, beta)`` and the zero-sequence."""
    a = alpha + zero
    b = -0.5 * alpha + 0.5 * SQRT3 * beta + zero
    c = -0.5 * alpha - 0.5 * SQRT3 * beta + zero
    return a, b, c


def park(alpha, beta, theta):
    """Return ``(d, q)`` by rotating ``(alpha, beta)`` through ``theta`` radians."""
    cos_theta = math.cos(theta)
    sin_theta = math.sin(theta)
    d = alpha * cos_theta + beta * sin_theta
    q = -alpha * sin_theta + beta * cos_theta
    return d, q


def park_inverse(d, q, theta):
    """Return ``(alpha, beta)`` by rotating ``(d, q)`` back through ``-theta``."""
    cos_theta = math.cos(theta)
    sin_theta = math.sin(theta)
    alpha = d * cos_theta - q * sin_theta
    beta = d * sin_theta + q * cos_theta
    return alpha, beta


def abc_to_dq(a, b, c, theta):
    """Return ``(d, q, zero)`` for phase quantities at electrical angle ``theta``."""
    alpha, beta, zero = clarke(a, b, c)
    d, q = park(alpha, beta, theta)
    return d, q, zero


def dq_to_abc(d, q, theta, zero=0.0):
    """Return ``(a, b, c)`` for a ``(d, q)`` vector at angle ``theta``."""
    alpha, beta = park_inverse(d, q, theta)
    return clarke_inverse(alpha, beta, zero)
