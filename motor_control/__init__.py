"""motor-control: dependency-free electric motor modelling and control.

A small, standard-library-only toolkit for electric drives: Clarke and Park
transforms, a DC motor model with a PI speed loop, a PMSM with field-oriented
control, space-vector PWM, six-step BLDC commutation, an RK4 plant simulation,
and SVG waveform plotting.

Author: Emir Erdemir
"""

from __future__ import annotations

from . import (
    dc_motor,
    plot,
    pmsm,
    simulate,
    sixstep,
    svpwm,
    transforms,
)

__all__ = [
    "dc_motor",
    "plot",
    "pmsm",
    "simulate",
    "sixstep",
    "svpwm",
    "transforms",
]
__version__ = "0.1.0"
