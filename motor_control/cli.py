"""Command line interface for motor-control.

Four subcommands are provided, each writing CSV, SVG and a ``summary.json``
into the output directory and printing an aligned summary:

``dc``
    A DC motor under a PI speed loop; writes ``dc.csv`` and two SVG waveforms.

``foc``
    A PMSM under field-oriented control; writes ``foc.csv`` and three SVG
    waveform plots.

``svpwm``
    Space-vector PWM duty cycles for a reference vector, plus an angle sweep;
    writes ``svpwm.csv`` and ``svpwm_duty.svg``.

``sixstep``
    The BLDC six-step commutation table; writes ``sixstep.csv`` and
    ``sixstep_voltages.svg``.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path

from . import dc_motor, plot, pmsm, simulate, sixstep, svpwm

__all__ = ["build_parser", "main"]


def _out_dir(args):
    directory = Path(args.out)
    directory.mkdir(parents=True, exist_ok=True)
    return directory


def _write_csv(path, header, rows):
    with open(path, "w", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(header)
        for row in rows:
            writer.writerow([round(value, 9) if isinstance(value, float) else value
                             for value in row])


def _write_json(path, data):
    with open(path, "w") as handle:
        json.dump(data, handle, indent=2)
        handle.write("\n")


def _field(label, value, width=20):
    print("  %-*s: %s" % (width, label, value))


def _dc_params(args):
    return {
        "Ra": args.Ra,
        "La": args.La,
        "Ke": args.Ke,
        "Kt": args.Kt,
        "J": args.J,
        "b": args.b,
    }


def _pmsm_params(args):
    return {
        "Rs": args.Rs,
        "Ld": args.Ld,
        "Lq": args.Lq,
        "lambda_m": args.flux,
        "p": args.poles,
        "J": args.J,
        "b": args.b,
    }


def _run_dc(args):
    out = _out_dir(args)
    params = _dc_params(args)
    records = simulate.run_dc(
        params,
        args.speed_ref,
        args.dt,
        args.steps,
        kp=args.kp,
        ki=args.ki,
        load_torque=args.load,
        voltage_limit=args.voltage_limit,
    )

    times = [record[0] for record in records]
    speeds = [record[1][1] for record in records]
    currents = [record[1][0] for record in records]
    torques = [params["Kt"] * current for current in currents]
    _write_csv(
        out / "dc.csv",
        ["time", "speed", "current", "voltage", "torque"],
        [
            (record[0], record[1][1], record[1][0], record[2],
             params["Kt"] * record[1][0])
            for record in records
        ],
    )
    plot.plot_waveforms(
        out / "dc_speed.svg",
        [("speed", times, speeds), ("reference", [times[0], times[-1]],
                                    [args.speed_ref, args.speed_ref])],
        title="DC motor speed (PI control)",
        ylabel="speed (rad/s)",
    )
    plot.plot_waveforms(
        out / "dc_current.svg",
        [("current", times, currents)],
        title="DC motor armature current",
        ylabel="current (A)",
        legend=False,
    )

    target = 0.9 * args.speed_ref
    rise_time = times[-1]
    for t, speed in zip(times, speeds):
        if speed >= target:
            rise_time = t
            break

    # Closed-loop operating point: at zero error the speed equals the reference,
    # and the required voltage and current follow from the steady-state equations.
    steady_current = (params["b"] * args.speed_ref + args.load) / params["Kt"]
    steady_voltage = params["Ra"] * steady_current + params["Ke"] * args.speed_ref
    steady = dc_motor.steady_state(steady_voltage, params, args.load)
    summary = {
        "speed_ref": args.speed_ref,
        "dt": args.dt,
        "steps": args.steps,
        "kp": args.kp,
        "ki": args.ki,
        "load_torque": args.load,
        "final_speed": speeds[-1],
        "final_current": currents[-1],
        "final_torque": torques[-1],
        "rise_time_90": rise_time,
        "steady_state_voltage": steady_voltage,
        "steady_state_current": steady["current"],
        "steady_state_speed": steady["speed"],
    }
    _write_json(out / "summary.json", summary)

    print("motor-control dc")
    _field("speed_ref", "%g rad/s" % args.speed_ref)
    _field("dt", "%g s" % args.dt)
    _field("steps", args.steps)
    _field("kp / ki", "%g / %g" % (args.kp, args.ki))
    _field("load_torque", "%g N m" % args.load)
    _field("final_speed", "%.4f rad/s" % speeds[-1])
    _field("final_current", "%.4f A" % currents[-1])
    _field("final_torque", "%.4f N m" % torques[-1])
    _field("rise_time_90", "%.4f s" % rise_time)
    _field("steady_state_speed", "%.4f rad/s" % steady["speed"])
    _field("steady_state_voltage", "%.4f V" % steady_voltage)
    _field("wrote", out / "dc.csv")
    _field("wrote", out / "dc_speed.svg")
    _field("wrote", out / "dc_current.svg")
    return 0


def _run_foc(args):
    out = _out_dir(args)
    params = _pmsm_params(args)
    controller = pmsm.FieldOrientedController(
        params,
        kp_current=args.kp_current,
        ki_current=args.ki_current,
        kp_speed=args.kp_speed,
        ki_speed=args.ki_speed,
        voltage_limit=args.voltage_limit,
        current_limit=args.current_limit,
    )
    records = simulate.run_foc(
        params,
        args.speed_ref,
        args.dt,
        args.steps,
        controller=controller,
        load_torque=args.load,
    )

    times = [record[0] for record in records]
    id_values = [record[1][0] for record in records]
    iq_values = [record[1][1] for record in records]
    speeds = [record[1][2] for record in records]
    vd_values = [record[2][0] for record in records]
    vq_values = [record[2][1] for record in records]
    torques = [pmsm.torque(record[1][0], record[1][1], params) for record in records]
    _write_csv(
        out / "foc.csv",
        ["time", "id", "iq", "speed", "vd", "vq", "torque"],
        [
            (record[0], record[1][0], record[1][1], record[1][2],
             record[2][0], record[2][1],
             pmsm.torque(record[1][0], record[1][1], params))
            for record in records
        ],
    )
    plot.plot_waveforms(
        out / "foc_speed.svg",
        [("speed", times, speeds), ("reference", [times[0], times[-1]],
                                    [args.speed_ref, args.speed_ref])],
        title="PMSM speed (field-oriented control)",
        ylabel="speed (rad/s)",
    )
    plot.plot_waveforms(
        out / "foc_currents.svg",
        [("id", times, id_values), ("iq", times, iq_values)],
        title="PMSM dq currents",
        ylabel="current (A)",
    )
    plot.plot_waveforms(
        out / "foc_voltages.svg",
        [("vd", times, vd_values), ("vq", times, vq_values)],
        title="PMSM dq voltages",
        ylabel="voltage (V)",
    )

    summary = {
        "speed_ref": args.speed_ref,
        "dt": args.dt,
        "steps": args.steps,
        "final_id": id_values[-1],
        "final_iq": iq_values[-1],
        "final_speed": speeds[-1],
        "final_torque": torques[-1],
        "load_torque": args.load,
        "torque_constant": 1.5 * args.poles * args.flux,
    }
    _write_json(out / "summary.json", summary)

    print("motor-control foc")
    _field("speed_ref", "%g rad/s" % args.speed_ref)
    _field("dt", "%g s" % args.dt)
    _field("steps", args.steps)
    _field("load_torque", "%g N m" % args.load)
    _field("final_id", "%.4f A" % id_values[-1])
    _field("final_iq", "%.4f A" % iq_values[-1])
    _field("final_speed", "%.4f rad/s" % speeds[-1])
    _field("final_torque", "%.4f N m" % torques[-1])
    _field("torque_constant", "%.4f N m/A" % summary["torque_constant"])
    _field("wrote", out / "foc.csv")
    _field("wrote", out / "foc_speed.svg")
    _field("wrote", out / "foc_currents.svg")
    _field("wrote", out / "foc_voltages.svg")
    return 0


def _run_svpwm(args):
    out = _out_dir(args)
    result = svpwm.duty_cycles(args.valpha, args.vbeta, args.vdc, args.ts)
    index = svpwm.modulation_index(args.valpha, args.vbeta, args.vdc)

    magnitude = math.hypot(args.valpha, args.vbeta)
    samples = max(args.samples, 1)
    sweep_rows = []
    angles = []
    da_values = []
    db_values = []
    dc_values = []
    for step in range(samples + 1):
        angle = 2.0 * math.pi * step / samples
        alpha = magnitude * math.cos(angle)
        beta = magnitude * math.sin(angle)
        entry = svpwm.duty_cycles(alpha, beta, args.vdc, args.ts)
        angles.append(angle)
        da_values.append(entry["da"])
        db_values.append(entry["db"])
        dc_values.append(entry["dc"])
        sweep_rows.append(
            (angle, entry["sector"], entry["t1"], entry["t2"], entry["t0"],
             entry["da"], entry["db"], entry["dc"])
        )
    _write_csv(
        out / "svpwm.csv",
        ["angle", "sector", "t1", "t2", "t0", "da", "db", "dc"],
        sweep_rows,
    )
    plot.plot_waveforms(
        out / "svpwm_duty.svg",
        [("da", angles, da_values), ("db", angles, db_values),
         ("dc", angles, dc_values)],
        title="SVPWM duty cycles over one revolution",
        xlabel="angle (rad)",
        ylabel="duty",
    )

    summary = {
        "valpha": args.valpha,
        "vbeta": args.vbeta,
        "vdc": args.vdc,
        "ts": args.ts,
        "sector": result["sector"],
        "modulation_index": index,
        "t1": result["t1"],
        "t2": result["t2"],
        "t0": result["t0"],
        "da": result["da"],
        "db": result["db"],
        "dc": result["dc"],
    }
    _write_json(out / "summary.json", summary)

    print("motor-control svpwm")
    _field("valpha / vbeta", "%g / %g" % (args.valpha, args.vbeta))
    _field("vdc", "%g" % args.vdc)
    _field("switching period", "%g" % args.ts)
    _field("sector", result["sector"])
    _field("modulation index", "%.6f" % index)
    _field("t1 / t2 / t0", "%.6f / %.6f / %.6f"
           % (result["t1"], result["t2"], result["t0"]))
    _field("duty da", "%.6f" % result["da"])
    _field("duty db", "%.6f" % result["db"])
    _field("duty dc", "%.6f" % result["dc"])
    _field("wrote", out / "svpwm.csv")
    _field("wrote", out / "svpwm_duty.svg")
    return 0


def _run_sixstep(args):
    out = _out_dir(args)
    rows = []
    va_values = []
    vb_values = []
    vc_values = []
    steps = []
    for hall in sixstep.HALL_SEQUENCE:
        entry = sixstep.commutation(hall)
        va, vb, vc = sixstep.phase_voltages(hall, args.vdc)
        rows.append(
            (hall, entry["high_name"], entry["low_name"],
             entry["floating_name"], va, vb, vc)
        )
        steps.append(hall)
        va_values.append(va)
        vb_values.append(vb)
        vc_values.append(vc)
    _write_csv(
        out / "sixstep.csv",
        ["hall", "high", "low", "floating", "va", "vb", "vc"],
        rows,
    )
    plot.plot_waveforms(
        out / "sixstep_voltages.svg",
        [("va", steps, va_values), ("vb", steps, vb_values),
         ("vc", steps, vc_values)],
        title="Six-step phase voltages",
        xlabel="Hall state",
        ylabel="voltage (V)",
    )

    summary = {
        "vdc": args.vdc,
        "sequence": list(sixstep.HALL_SEQUENCE),
        "table": [
            {
                "hall": hall,
                "high": entry["high_name"],
                "low": entry["low_name"],
                "floating": entry["floating_name"],
            }
            for hall, entry in zip(sixstep.HALL_SEQUENCE, sixstep.six_step_sequence())
        ],
    }
    _write_json(out / "summary.json", summary)

    print("motor-control sixstep")
    _field("vdc", "%g" % args.vdc)
    _field("sequence", " ".join(str(h) for h in sixstep.HALL_SEQUENCE))
    print("  commutation table     :")
    for entry in sixstep.six_step_sequence():
        print(
            "    hall %d -> %s high / %s low / %s float"
            % (entry["hall"], entry["high_name"], entry["low_name"],
               entry["floating_name"])
        )
    _field("wrote", out / "sixstep.csv")
    _field("wrote", out / "sixstep_voltages.svg")
    return 0


def build_parser():
    """Build and return the argument parser for the ``motor-control`` CLI."""
    parser = argparse.ArgumentParser(
        prog="motor-control",
        description="Dependency-free electric motor modelling and control.",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    dp = sub.add_parser("dc", help="DC motor with a PI speed loop")
    dp.add_argument("--speed-ref", dest="speed_ref", type=float, default=100.0)
    dp.add_argument("--dt", type=float, default=0.001)
    dp.add_argument("--steps", type=int, default=6000)
    dp.add_argument("--kp", type=float, default=0.1)
    dp.add_argument("--ki", type=float, default=0.1)
    dp.add_argument("--load", type=float, default=0.0)
    dp.add_argument("--voltage-limit", dest="voltage_limit", type=float, default=24.0)
    dp.add_argument("--Ra", type=float, default=1.0)
    dp.add_argument("--La", type=float, default=0.5)
    dp.add_argument("--Ke", type=float, default=0.1)
    dp.add_argument("--Kt", type=float, default=0.1)
    dp.add_argument("--J", type=float, default=0.01)
    dp.add_argument("--b", type=float, default=0.0005)
    dp.add_argument("--out", default="out", help="output directory")
    dp.set_defaults(func=_run_dc)

    fp = sub.add_parser("foc", help="PMSM with field-oriented control")
    fp.add_argument("--speed-ref", dest="speed_ref", type=float, default=80.0)
    fp.add_argument("--dt", type=float, default=1e-4)
    fp.add_argument("--steps", type=int, default=8000)
    fp.add_argument("--load", type=float, default=0.02)
    fp.add_argument("--kp-current", dest="kp_current", type=float, default=1.0)
    fp.add_argument("--ki-current", dest="ki_current", type=float, default=200.0)
    fp.add_argument("--kp-speed", dest="kp_speed", type=float, default=0.02)
    fp.add_argument("--ki-speed", dest="ki_speed", type=float, default=0.5)
    fp.add_argument("--voltage-limit", dest="voltage_limit", type=float, default=24.0)
    fp.add_argument("--current-limit", dest="current_limit", type=float, default=10.0)
    fp.add_argument("--Rs", type=float, default=0.5)
    fp.add_argument("--Ld", type=float, default=0.005)
    fp.add_argument("--Lq", type=float, default=0.005)
    fp.add_argument("--flux", type=float, default=0.05)
    fp.add_argument("--poles", type=int, default=4)
    fp.add_argument("--J", type=float, default=1e-4)
    fp.add_argument("--b", type=float, default=1e-5)
    fp.add_argument("--out", default="out", help="output directory")
    fp.set_defaults(func=_run_foc)

    vp = sub.add_parser("svpwm", help="space-vector PWM duty cycles")
    vp.add_argument("--valpha", type=float, default=0.0)
    vp.add_argument("--vbeta", type=float, default=10.0)
    vp.add_argument("--vdc", type=float, default=24.0)
    vp.add_argument("--ts", type=float, default=1.0)
    vp.add_argument("--samples", type=int, default=360)
    vp.add_argument("--out", default="out", help="output directory")
    vp.set_defaults(func=_run_svpwm)

    xp = sub.add_parser("sixstep", help="BLDC six-step commutation table")
    xp.add_argument("--vdc", type=float, default=24.0)
    xp.add_argument("--out", default="out", help="output directory")
    xp.set_defaults(func=_run_sixstep)

    return parser


def main(argv=None):
    """Entry point.  ``argv`` defaults to ``sys.argv[1:]`` when ``None``."""
    parser = build_parser()
    args = parser.parse_args(argv)
    return args.func(args)
