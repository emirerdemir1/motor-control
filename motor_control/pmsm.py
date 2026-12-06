"""A permanent-magnet synchronous machine (PMSM) in the dq frame, with FOC.

The machine is modelled in the rotor ``(d, q)`` frame at electrical speed
``omega_e = p * omega_m``::

    Ld * did/dt = vd - Rs * id + omega_e * Lq * iq
    Lq * diq/dt = vq - Rs * iq - omega_e * (Ld * id + lambda_m)
    J  * dwm/dt = Te - TL - b * omega_m

where ``p`` is the number of pole pairs and ``lambda_m`` the permanent-magnet
flux linkage.  The electromagnetic torque is::

    Te = 1.5 * p * (lambda_m * iq + (Ld - Lq) * id * iq)

which collapses to ``Te = 1.5 * p * lambda_m * iq`` for a surface machine
(``Ld == Lq``).  Field-oriented control regulates ``id`` and ``iq`` with PI
loops (``id`` reference zero for a surface machine) and an outer speed loop
that produces the ``iq`` reference.

Only the Python standard library is used.
"""

from __future__ import annotations

import math

from .dc_motor import PIController

__all__ = [
    "DEFAULT_PARAMS",
    "torque",
    "electrical_speed",
    "electrical_angle",
    "derivs",
    "FieldOrientedController",
]

#: A small surface-mounted default machine (SI units).
DEFAULT_PARAMS = {
    "Rs": 0.5,
    "Ld": 0.005,
    "Lq": 0.005,
    "lambda_m": 0.05,
    "p": 4,
    "J": 1e-4,
    "b": 1e-5,
}


def torque(id_current, iq_current, params=None, pole_pairs=None):
    """Return the electromagnetic torque of the machine.

    ``pole_pairs`` overrides ``params["p"]`` when given.
    """
    p = DEFAULT_PARAMS if params is None else params
    poles = p["p"] if pole_pairs is None else pole_pairs
    return 1.5 * poles * (
        p["lambda_m"] * iq_current
        + (p["Ld"] - p["Lq"]) * id_current * iq_current
    )


def electrical_speed(mechanical_speed, params=None):
    """Return the electrical speed ``p * omega_m``."""
    p = DEFAULT_PARAMS if params is None else params
    return p["p"] * mechanical_speed


def electrical_angle(mechanical_angle, params=None):
    """Return the electrical angle ``p * theta_m`` wrapped to ``[0, 2*pi)``."""
    p = DEFAULT_PARAMS if params is None else params
    return (p["p"] * mechanical_angle) % (2.0 * math.pi)


def derivs(state, vd, vq, params=None, load_torque=0.0):
    """Return ``(did/dt, diq/dt, domega_m/dt)`` for state ``(id, iq, omega_m)``."""
    p = DEFAULT_PARAMS if params is None else params
    id_current, iq_current, speed = state
    omega_e = p["p"] * speed
    did = (vd - p["Rs"] * id_current + omega_e * p["Lq"] * iq_current) / p["Ld"]
    diq = (
        vq
        - p["Rs"] * iq_current
        - omega_e * (p["Ld"] * id_current + p["lambda_m"])
    ) / p["Lq"]
    electromagnetic = torque(id_current, iq_current, p)
    domega = (electromagnetic - load_torque - p["b"] * speed) / p["J"]
    return did, diq, domega


class FieldOrientedController:
    """Field-oriented current control with PI loops.

    A ``d`` loop holds ``id`` at its reference, a ``q`` loop tracks ``iq``, and
    an outer speed loop produces the ``iq`` reference from a speed error.
    """

    def __init__(
        self,
        params=None,
        kp_current=1.0,
        ki_current=200.0,
        kp_speed=0.02,
        ki_speed=0.5,
        voltage_limit=24.0,
        current_limit=10.0,
    ):
        self.params = DEFAULT_PARAMS if params is None else params
        self.d_controller = PIController(
            kp_current, ki_current, output_limit=voltage_limit
        )
        self.q_controller = PIController(
            kp_current, ki_current, output_limit=voltage_limit
        )
        self.speed_controller = PIController(
            kp_speed, ki_speed, output_limit=current_limit
        )

    def reset(self):
        """Reset all three integral states."""
        self.d_controller.reset()
        self.q_controller.reset()
        self.speed_controller.reset()

    def current_control(self, id_ref, iq_ref, id_measured, iq_measured, dt):
        """Return ``(vd, vq)`` from the two current PI loops."""
        vd = self.d_controller.update(id_ref, id_measured, dt)
        vq = self.q_controller.update(iq_ref, iq_measured, dt)
        return vd, vq

    def speed_control(self, speed_ref, speed_measured, dt):
        """Return the ``iq`` reference from the outer speed PI loop."""
        return self.speed_controller.update(speed_ref, speed_measured, dt)
