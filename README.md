# motor-control

[![tests](https://github.com/emirerdemir1/motor-control/actions/workflows/tests.yml/badge.svg)](https://github.com/emirerdemir1/motor-control/actions/workflows/tests.yml)

**Dependency-free electric motor modelling and control, written from scratch.**

`motor-control` is a small, pure-Python toolkit for electric drives: the Clarke
and Park transforms, a brushed DC motor model with a PI speed loop, a permanent
magnet synchronous machine (PMSM) with field-oriented control, space-vector PWM,
BLDC six-step commutation, and an RK4 plant simulation. Everything is
implemented by hand using only the Python standard library — no NumPy, no SciPy,
no Matplotlib. It is useful as a reference implementation, a teaching aid, and a
lightweight command-line tool for sizing and sanity-checking a drive.

- Pure standard library: `math`, `csv`, `json`, `argparse`, `pathlib`.
- Python 3.9+ compatible.
- Amplitude-invariant Clarke/Park transforms and exact inverses.
- DC and PMSM models with closed-form operating points and PI controllers.
- Space-vector PWM (sectors, dwell times, duty cycles) and six-step commutation.
- A CLI (`dc`, `foc`, `svpwm`, `sixstep`) that writes CSV, JSON and SVG.

## Modules

| Module | Contents |
| --- | --- |
| `motor_control/transforms.py` | `clarke`, `clarke_inverse`, `park`, `park_inverse`, `abc_to_dq`, `dq_to_abc` |
| `motor_control/dc_motor.py` | `derivs`, `steady_state`, `steady_state_speed`, `stored_energy`, `PIController` |
| `motor_control/pmsm.py` | `torque`, `electrical_speed`, `derivs`, `FieldOrientedController` |
| `motor_control/svpwm.py` | `sector`, `modulation_index`, `dwell_times`, `duty_cycles`, `phase_voltages` |
| `motor_control/sixstep.py` | `hall_state`, `commutation`, `six_step_sequence`, `next_hall`, `COMMUTATION` |
| `motor_control/simulate.py` | `rk4_step`, `simulate`, `run_dc`, `run_foc` |
| `motor_control/plot.py` | `line_plot`, `plot_waveforms`, `render_svg`, `save_svg` |
| `motor_control/cli.py` | `build_parser`, `main` — the `dc`, `foc`, `svpwm`, `sixstep` subcommands |
| `motor_control/__main__.py` | Enables `python -m motor_control` |

## The models

Amplitude-invariant Clarke and Park transforms (`theta` is the electrical angle):

```
alpha = (2/3) * (a - b/2 - c/2)          d =  alpha * cos(theta) + beta * sin(theta)
beta  = (b - c) / sqrt(3)                q = -alpha * sin(theta) + beta * cos(theta)
```

Brushed DC motor (armature current `ia`, speed `omega`):

```
La * dia/dt   = V  - Ra * ia - Ke * omega
J  * domega/dt = Kt * ia - b * omega - TL         omega_ss = (V - Ia * Ra) / Ke
```

PMSM in the rotor dq frame (pole pairs `p`, flux linkage `lambda_m`):

```
Ld * did/dt = vd - Rs * id + omega_e * Lq * iq
Lq * diq/dt = vq - Rs * iq - omega_e * (Ld * id + lambda_m)
Te = 1.5 * p * (lambda_m * iq + (Ld - Lq) * id * iq)
```

Space-vector PWM dwell times inside a sector (`k = sqrt(3) * |Vref| / Vdc`):

```
t1 = Ts * k * sin(60 deg - theta)      t2 = Ts * k * sin(theta)      t0 = Ts - t1 - t2
```

## Installation

```bash
pip install .
```

or, for development, simply run from the repository root without installing:

```bash
python -m motor_control --help
```

## Command line usage

### `dc` — DC motor with a PI speed loop

Simulates a DC motor under a PI speed controller and writes `dc.csv`
(`time,speed,current,voltage,torque`) plus `dc_speed.svg` and `dc_current.svg`.

```bash
python -m motor_control dc
```

Real output:

```text
motor-control dc
  speed_ref           : 100 rad/s
  dt                  : 0.001 s
  steps               : 6000
  kp / ki             : 0.1 / 0.1
  load_torque         : 0 N m
  final_speed         : 99.8706 rad/s
  final_current       : 0.5296 A
  final_torque        : 0.0530 N m
  rise_time_90        : 1.5360 s
  steady_state_speed  : 100.0000 rad/s
  steady_state_voltage: 10.5000 V
  wrote               : out\dc.csv
  wrote               : out\dc_speed.svg
  wrote               : out\dc_current.svg
```

The first few lines of `dc.csv`:

```text
time,speed,current,voltage,torque
0.0,0.0,0.0,10.01,0.0
0.001,0.000100032,0.019999987,10.019989987,0.001999999
0.002,0.000399953,0.039979933,10.029959955,0.003997993
```

The generated `summary.json`:

```json
{
  "speed_ref": 100.0,
  "dt": 0.001,
  "steps": 6000,
  "kp": 0.1,
  "ki": 0.1,
  "load_torque": 0.0,
  "final_speed": 99.87057351277927,
  "final_current": 0.529562863544987,
  "final_torque": 0.052956286354498706,
  "rise_time_90": 1.5359999999999416,
  "steady_state_voltage": 10.5,
  "steady_state_current": 0.5,
  "steady_state_speed": 99.99999999999999
}
```

### `foc` — PMSM with field-oriented control

Runs a PMSM under FOC (d/q current PI loops plus an outer speed loop) and writes
`foc.csv` (`time,id,iq,speed,vd,vq,torque`) plus `foc_speed.svg`,
`foc_currents.svg` and `foc_voltages.svg`.

```bash
python -m motor_control foc
```

Real output:

```text
motor-control foc
  speed_ref           : 80 rad/s
  dt                  : 0.0001 s
  steps               : 8000
  load_torque         : 0.02 N m
  final_id            : -0.0001 A
  final_iq            : 0.0702 A
  final_speed         : 80.0133 rad/s
  final_torque        : 0.0211 N m
  torque_constant     : 0.3000 N m/A
  wrote               : out\foc.csv
  wrote               : out\foc_speed.svg
  wrote               : out\foc_currents.svg
  wrote               : out\foc_voltages.svg
```

The first few lines of `foc.csv`:

```text
time,id,iq,speed,vd,vq,torque
0.0,0.0,0.0,0.0,0.0,1.63608,0.0
0.0001,-7.1e-08,0.032591887,-0.015104497,7.2e-08,1.639305177,0.009777566
0.0002,-4.36e-07,0.06496433,-0.020463323,4.46e-07,1.641989868,0.019489299
```

The generated `summary.json`:

```json
{
  "speed_ref": 80.0,
  "dt": 0.0001,
  "steps": 8000,
  "final_id": -9.36052537011346e-05,
  "final_iq": 0.07019598829426962,
  "final_speed": 80.01328667038425,
  "final_torque": 0.02105879648828089,
  "load_torque": 0.02,
  "torque_constant": 0.30000000000000004
}
```

### `svpwm` — space-vector PWM duty cycles

Computes the sector, dwell times and phase duty cycles for a reference voltage
vector, and sweeps one electrical revolution into `svpwm.csv`
(`angle,sector,t1,t2,t0,da,db,dc`) and `svpwm_duty.svg`.

```bash
python -m motor_control svpwm --valpha 0 --vbeta 10 --vdc 24
```

Real output:

```text
motor-control svpwm
  valpha / vbeta      : 0 / 10
  vdc                 : 24
  switching period    : 1
  sector              : 2
  modulation index    : 0.721688
  t1 / t2 / t0        : 0.360844 / 0.360844 / 0.278312
  duty da             : 0.500000
  duty db             : 0.860844
  duty dc             : 0.139156
  wrote               : out\svpwm.csv
  wrote               : out\svpwm_duty.svg
```

The first few lines of `svpwm.csv`:

```text
angle,sector,t1,t2,t0,da,db,dc
0.0,1,0.625,0.0,0.375,0.8125,0.1875,0.1875
0.017453293,1,0.618607215,0.012595189,0.368797596,0.815601202,0.196993987,0.184398798
0.034906585,1,0.612025996,0.025186542,0.362787462,0.818606269,0.206580273,0.181393731
```

### `sixstep` — BLDC six-step commutation

Prints the commutation table and writes `sixstep.csv`
(`hall,high,low,floating,va,vb,vc`) plus `sixstep_voltages.svg`.

```bash
python -m motor_control sixstep
```

Real output:

```text
motor-control sixstep
  vdc                 : 24
  sequence            : 1 3 2 6 4 5
  commutation table     :
    hall 1 -> a high / b low / c float
    hall 3 -> b high / c low / a float
    hall 2 -> a high / c low / b float
    hall 6 -> c high / b low / a float
    hall 4 -> b high / a low / c float
    hall 5 -> c high / a low / b float
  wrote               : out\sixstep.csv
  wrote               : out\sixstep_voltages.svg
```

The generated `sixstep.csv`:

```text
hall,high,low,floating,va,vb,vc
1,a,b,c,12.0,-12.0,0.0
3,b,c,a,0.0,12.0,-12.0
2,a,c,b,12.0,0.0,-12.0
6,c,b,a,0.0,-12.0,12.0
4,b,a,c,-12.0,12.0,0.0
5,c,a,b,-12.0,0.0,12.0
```

## Library usage

```python
from motor_control.transforms import clarke, park, abc_to_dq, dq_to_abc
from motor_control.dc_motor import steady_state, DEFAULT_PARAMS
from motor_control.svpwm import duty_cycles

# Balanced three-phase currents map to a vector of the same amplitude.
alpha, beta, zero = clarke(1.0, -0.5, -0.5)     # -> (1.0, 0.0, 0.0)

# Rotate into the synchronous dq frame at 90 degrees.
d, q = park(alpha, beta, 1.5707963267948966)    # -> (0.0, -1.0)

# Steady-state DC motor operating point at V = 24 V.
point = steady_state(24.0, DEFAULT_PARAMS)
print(point["speed"])                            # -> 228.57... rad/s

# A purely q-axis reference at the linear limit gives da, db, dc = 0.5, 1.0, 0.0.
duties = duty_cycles(0.0, 24.0 / 3.0 ** 0.5, 24.0)
print(duties["da"], duties["db"], duties["dc"])
```

## Tests

The test suite covers the Clarke/Park transforms and their round trips, the DC
motor model and energy conservation, the PMSM torque law and FOC, SVPWM sectors,
dwell times and duty cycles, the six-step commutation table, the RK4 integrator,
the SVG plotting helpers and the CLI. It uses hand-computed known values, for
example the blinker-style checks: `park(1, 0, 90 deg) = (0, -1)`, the DC
steady-state speed `(V - Ia*Ra)/Ke`, the FOC torque `1.5 * p * lambda_m * iq`,
and the purely q-axis SVPWM duty cycles `(0.5, 1.0, 0.0)`. Run it with:

```bash
python -m unittest discover -s tests -t .
```

Expected result:

```text
Ran 115 tests in ...s

OK
```

On Windows PowerShell, `unittest` writes its progress to stderr, so the shell
may report a non-zero exit code even when the run ends with `OK`; trust the
`OK` line.

## License

MIT License. See [LICENSE](LICENSE).

Copyright (c) 2026 Emir Erdemir.

## Related repositories

- [signal-lab](https://github.com/emirerdemir1/signal-lab)
- [rlc-response](https://github.com/emirerdemir1/rlc-response)
- [control-systems](https://github.com/emirerdemir1/control-systems)
