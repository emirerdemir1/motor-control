"""RK4 time-stepping simulation of the plant and its controller, from scratch.

:func:`rk4_step` advances one vector state with the classical fourth-order
Runge-Kutta method.  :func:`simulate` drives any plant derivative with a control
callback evaluated once per step, so the controller and the plant are integrated
together.  :func:`run_dc` and :func:`run_foc` assemble the DC motor and the PMSM
with their PI controllers.

The derivative has the signature ``deriv(t, y, u)`` returning ``dy/dt``, and the
control callback has the signature ``control(t, y)`` returning the input ``u``.

Only the Python standard library is used.
"""

from __future__ import annotations

from . import dc_motor, pmsm

__all__ = ["rk4_step", "simulate", "run_dc", "run_foc"]


def _add_scaled(state, derivative, scale):
    return tuple(state[i] + scale * derivative[i] for i in range(len(state)))


def rk4_step(deriv, t, state, dt, inputs):
    """Return ``state`` advanced one RK4 step of size ``dt``.

    ``deriv(t, state, inputs)`` returns the state derivative.
    """
    k1 = deriv(t, state, inputs)
    k2 = deriv(t + 0.5 * dt, _add_scaled(state, k1, 0.5 * dt), inputs)
    k3 = deriv(t + 0.5 * dt, _add_scaled(state, k2, 0.5 * dt), inputs)
    k4 = deriv(t + dt, _add_scaled(state, k3, dt), inputs)
    return tuple(
        state[i] + dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i])
        for i in range(len(state))
    )


def simulate(deriv, initial_state, dt, steps, control, t0=0.0):
    """Integrate ``deriv`` for ``steps`` steps and return sampled records.

    Returns ``[(t, state, inputs), ...]`` with ``steps + 1`` records.  The
    input is held constant over each step (zero-order hold).
    """
    if steps < 0:
        raise ValueError("steps must be >= 0, got %d" % steps)
    state = tuple(float(value) for value in initial_state)
    t = float(t0)
    records = []
    for index in range(steps + 1):
        inputs = control(t, state)
        records.append((t, state, inputs))
        if index < steps:
            state = rk4_step(deriv, t, state, dt, inputs)
            t += dt
    return records


def run_dc(
    params,
    speed_ref,
    dt,
    steps,
    kp=0.5,
    ki=5.0,
    load_torque=0.0,
    voltage_limit=24.0,
):
    """Simulate the DC motor under a PI speed loop.

    Returns ``[(t, (ia, omega), voltage), ...]``.
    """
    controller = dc_motor.PIController(kp, ki, output_limit=voltage_limit)

    def deriv(t, state, inputs):
        return dc_motor.derivs(state, inputs, params, load_torque)

    def control(t, state):
        return controller.update(speed_ref, state[1], dt)

    return simulate(deriv, (0.0, 0.0), dt, steps, control)


def run_foc(
    params,
    speed_ref,
    dt,
    steps,
    controller=None,
    load_torque=0.0,
    iq_ref=None,
):
    """Simulate the PMSM under field-oriented control.

    When ``iq_ref`` is given the outer speed loop is bypassed and that current
    reference is held; otherwise the speed loop produces the ``iq`` reference.
    Returns ``[(t, (id, iq, omega_m), (vd, vq, iq_command)), ...]``.
    """
    if controller is None:
        controller = pmsm.FieldOrientedController(params)

    def deriv(t, state, inputs):
        return pmsm.derivs(state, inputs[0], inputs[1], params, load_torque)

    def control(t, state):
        if iq_ref is None:
            command = controller.speed_control(speed_ref, state[2], dt)
        else:
            command = iq_ref
        vd, vq = controller.current_control(0.0, command, state[0], state[1], dt)
        return (vd, vq, command)

    return simulate(deriv, (0.0, 0.0, 0.0), dt, steps, control)
