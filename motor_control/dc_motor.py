"""A brushed DC motor model, its operating point, and a PI speed loop.

The motor is described by the coupled electrical and mechanical equations::

    La * dia/dt   = V  - Ra * ia - Ke * omega
    J  * domega/dt = Kt * ia - b * omega - TL

with armature current ``ia``, angular speed ``omega``, applied voltage ``V``,
load torque ``TL``, resistance ``Ra``, inductance ``La``, back-EMF constant
``Ke``, torque constant ``Kt``, inertia ``J`` and viscous friction ``b``.

This module provides the derivative, a closed-form steady state, the operating
point, energy bookkeeping used to check conservation, and a small PI controller
with output and integral limits (anti-windup).

Only the Python standard library is used.
"""

from __future__ import annotations

__all__ = [
    "DEFAULT_PARAMS",
    "derivs",
    "steady_state",
    "steady_state_speed",
    "electrical_power",
    "copper_loss",
    "mechanical_power",
    "stored_energy",
    "PIController",
]

#: A small, stable default motor (SI units).
DEFAULT_PARAMS = {
    "Ra": 1.0,
    "La": 0.5,
    "Ke": 0.1,
    "Kt": 0.1,
    "J": 0.01,
    "b": 0.0005,
}


def derivs(state, voltage, params=None, load_torque=0.0):
    """Return ``(dia/dt, domega/dt)`` for state ``(ia, omega)``.

    ``params`` defaults to :data:`DEFAULT_PARAMS`.
    """
    p = DEFAULT_PARAMS if params is None else params
    current, speed = state
    di = (voltage - p["Ra"] * current - p["Ke"] * speed) / p["La"]
    dw = (p["Kt"] * current - p["b"] * speed - load_torque) / p["J"]
    return di, dw


def steady_state(voltage, params=None, load_torque=0.0):
    """Return the steady operating point as a dict.

    Keys are ``current``, ``speed`` and ``torque``.  Setting both derivatives
    to zero gives::

        omega = (Kt * V / Ra - TL) / (Kt * Ke / Ra + b)
        ia    = (V - Ke * omega) / Ra
    """
    p = DEFAULT_PARAMS if params is None else params
    speed_denominator = p["Kt"] * p["Ke"] / p["Ra"] + p["b"]
    speed = (p["Kt"] * voltage / p["Ra"] - load_torque) / speed_denominator
    current = (voltage - p["Ke"] * speed) / p["Ra"]
    return {
        "current": current,
        "speed": speed,
        "torque": p["Kt"] * current,
    }


def steady_state_speed(voltage, current, params=None):
    """Return the speed ``(V - Ia * Ra) / Ke`` at a given armature current."""
    p = DEFAULT_PARAMS if params is None else params
    return (voltage - current * p["Ra"]) / p["Ke"]


def electrical_power(voltage, current):
    """Return the electrical power delivered to the motor ``V * ia``."""
    return voltage * current


def copper_loss(current, resistance):
    """Return the armature copper loss ``Ra * ia^2``."""
    return resistance * current * current


def mechanical_power(torque, speed):
    """Return the mechanical power ``T * omega``."""
    return torque * speed


def stored_energy(state, params=None):
    """Return the stored energy ``0.5*La*ia^2 + 0.5*J*omega^2``."""
    p = DEFAULT_PARAMS if params is None else params
    current, speed = state
    return 0.5 * p["La"] * current * current + 0.5 * p["J"] * speed * speed


class PIController:
    """A PI controller with optional output and integral limits.

    ``update(setpoint, measurement, dt)`` returns
    ``kp * error + ki * integral``.  The integral is frozen while the output is
    saturated (simple anti-windup).
    """

    def __init__(self, kp, ki, output_limit=None, integral_limit=None):
        self.kp = float(kp)
        self.ki = float(ki)
        self.output_limit = output_limit
        self.integral_limit = integral_limit
        self.integral = 0.0

    def reset(self):
        """Set the integral state back to zero."""
        self.integral = 0.0

    def update(self, setpoint, measurement, dt):
        """Return the controller output for one time step of length ``dt``."""
        error = setpoint - measurement
        candidate = self.integral + error * dt
        if self.integral_limit is not None:
            candidate = max(-self.integral_limit, min(self.integral_limit, candidate))
        output = self.kp * error + self.ki * candidate
        if self.output_limit is not None:
            limited = max(-self.output_limit, min(self.output_limit, output))
            if abs(output) > self.output_limit:
                # Reject the integral step that pushed the output into saturation.
                return limited
            output = limited
        self.integral = candidate
        return output
