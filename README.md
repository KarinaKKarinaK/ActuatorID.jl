# ActuatorID.jl

[![CI](https://github.com/KarinaKKarinaK/ActuatorID.jl/actions/workflows/ci.yml/badge.svg)](https://github.com/KarinaKKarinaK/ActuatorID.jl/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![Julia 1.10+](https://img.shields.io/badge/julia-1.10%2B-9558b2.svg)](https://julialang.org)

Fit the friction, controller gains, torque limit and delay of a robot arm servo from a
log of commanded and measured joint angles.

A simulator moves like the textbook motor. A real joint has friction, a torque limit
and a delay that the textbook does not know about. ActuatorID.jl measures them from a
few seconds of logged motion, with error bars, so a simulated arm can be made to move
like the real one and a joint that has changed can be found.

<p align="center"><img src="docs/report.png" width="640" alt="Report of a fit: a table of fitted parameters with standard errors, the commanded, measured and modelled joint angle over eight seconds, and the residual"></p>

<p align="center"><sub>The report for one SO-101 wrist joint simulated in MuJoCo. Model and measurement differ by 0.47 mrad RMS; the encoder step is 1.5 mrad.</sub></p>

> **Status.** Every result in this README comes from simulated data: synthetic logs and
> the SO-101 model in MuJoCo. No log from a physical arm has been fitted yet. The serial
> logger in `hardware/` has not been run on hardware.

## Contents

- [Quick start](#quick-start)
- [The model](#the-model)
- [How the fit works](#how-the-fit-works)
- [Validation](#validation)
- [Speed](#speed)
- [Using it on a real arm](#using-it-on-a-real-arm)
- [Applications](#applications)
- [Limits](#limits)
- [Roadmap](#roadmap)
- [Development](#development)

## Quick start

Needs Julia 1.10 or newer.

```julia
using Pkg
Pkg.add(url = "https://github.com/KarinaKKarinaK/ActuatorID.jl")
```

```julia
using ActuatorID

log = load_log("wrist_roll.csv")                 # columns: t, command, angle
result = fit(log.t, log.command, log.angle)      # add gravity = true for a loaded joint
report("wrist_roll.html", log, result)           # open in a browser
```

```
FitResult: rmse 0.00201 rad, converged
  k                  179.77 ± 0.386      1/s²
  kv                 7.9044 ± 0.225      1/s
  b                   6.117 ± 0.228      1/s
  c                  2.9771 ± 0.0297     rad/s²
  limit              60.116 ± 0.501      rad/s²
  delay            0.029881 ± 0.000135   s
```

No log yet? `julia --project examples/quickstart.jl` makes a noisy log of a joint with
known parameters, fits it and writes a report. The values above are its output; the
true ones were 180, 8, 6, 3, 60 and 0.03.

From a shell:

```sh
julia --project bin/fit_log.jl wrist_roll.csv --report wrist_roll.html
```

## The model

One joint, position controlled, as in a bus servo:

```
acceleration = clamp(k * (command(t - delay) - angle) - kv * speed, -limit, limit)
               - b * speed - c * sign(speed)
               + gravity_sin * sin(angle) + gravity_cos * cos(angle)
```

| Parameter | Unit | Meaning |
|---|---|---|
| `k` | 1/s² | position gain of the motor controller |
| `kv` | 1/s | velocity gain of the motor controller |
| `b` | 1/s | viscous friction of the joint |
| `c` | rad/s² | Coulomb friction of the joint |
| `limit` | rad/s² | largest acceleration the motor can produce, its torque limit |
| `delay` | s | time from a command to the motor acting on it |
| `gravity_sin`, `gravity_cos` | rad/s² | gravity load on the joint |

Angle data cannot separate the inertia from the torques, so every parameter is the
physical value divided by the inertia the joint moves. To get newton metres, multiply
by that inertia.

This is the same structure as the Feetech STS3215 joints in the SO-101 MuJoCo model
published by [TheRobotStudio](https://github.com/TheRobotStudio/SO-ARM100) (commit
`141aea7`), which the validation below uses as ground truth:

| Quantity in that model | Value | Parameter here |
|---|---|---|
| Rotor inertia (armature) | 0.028 kg m² | divides everything |
| Position gain | 36 or 65.4 N m/rad | `k` |
| Velocity gain | 3.2 or 2.81 N m s/rad | `kv` |
| Joint damping | 0.6 N m s/rad | `b` |
| Friction loss | 0.05 N m | `c` |
| Actuator force range | 2.94 N m | `limit` |

For a wrist joint that gives roughly `k` 1270, `kv` 113, `b` 21, `c` 1.8 and `limit` 104.

## How the fit works

1. **Simulate.** The model is an ordinary differential equation, solved with the
   Tsit5 Runge-Kutta method from [OrdinaryDiffEq.jl](https://github.com/SciML/OrdinaryDiffEq.jl).
2. **Differentiate.** [ForwardDiff.jl](https://github.com/JuliaDiff/ForwardDiff.jl) carries
   derivatives through the solver, so the gradient of the error with respect to every
   parameter is exact. A test compares it with finite differences: the two only agree
   once the solver runs four orders of magnitude tighter than the fit needs.
3. **Optimize.** L-BFGS from [Optim.jl](https://github.com/JuliaNLSolvers/Optim.jl), started
   from four guesses that span slow to fast joints; the best result is kept. Gains and
   friction are searched in log space so they stay positive.
4. **Error bars.** Standard errors come from the sensitivity of the model to each
   parameter and the noise left after the fit. If a log cannot pin a parameter down,
   for example the torque limit when the motor never saturated, its error is reported
   as `Inf`.

## Validation

**Synthetic logs.** A joint with known parameters is simulated, sensor noise of 2 mrad
is added, and the fit has to find the parameters again. The tests check that the error
left over equals the noise that was added and that the true values lie inside the
reported error bars.

**An independent physics engine.** `validation/mujoco_log.py` moves each joint of the
SO-101 model in MuJoCo through the test signal and records what a logger on the real
arm would see: time, commanded angle, and measured angle rounded to the 4096 counts
per turn of the real encoder. The fit never sees MuJoCo's parameters. The table shows
how far each fitted value is from the true one, with logs sampled at 500 Hz:

| Joint | `k` | `kv` | `b` | `limit` | `c` | RMS error left |
|---|---|---|---|---|---|---|
| shoulder_pan | -5.5% | -6.0% | -2.9% | -3.7% | -17.1% | 0.48 mrad |
| shoulder_lift | -1.9% | -1.7% | -2.6% | -2.8% | -30.1% | 0.52 mrad |
| elbow_flex | -3.3% | -3.5% | -2.9% | -3.2% | -28.3% | 0.52 mrad |
| wrist_flex | -3.3% | -4.3% | -0.0% | -1.7% | -2.4% | 0.47 mrad |
| wrist_roll | -3.0% | -3.7% | -1.6% | -2.6% | -7.2% | 0.48 mrad |

What this shows:

- Gains, damping and torque limit come back within 6%. The error left over is at the
  floor set by the encoder: a 1.5 mrad step gives 0.44 mrad of rounding noise.
- Coulomb friction is the weakest estimate, up to 30% low. It is small in this model
  and partly hidden by the gravity terms.
- The fitted delay is about 1 ms. MuJoCo has none; a command held between samples
  looks like half a sample of delay.
- The same logs sampled at 100 Hz are much worse for the stiff wrist joints: gains up
  to 32% off, torque limit up to 17% low, and the error bars are too narrow there.
  **Log at 250 Hz or more.**

Reproduce with `julia --project validation/validate.jl validation/data/500hz` (or
`100hz`). The logs are in the repository; regenerating them needs `mujoco` and the
SO-101 model file.

## Speed

The same model and fit were written twice: once with this package and once with NumPy
and SciPy (`benchmark/fit_scipy.py`), using the same solver family and tolerance, the
same starting point and the same optimizer family. One 8 second log at 100 Hz, true
values 180, 8, 6, 3, 60 and 0.03:

| | ActuatorID.jl | NumPy and SciPy |
|---|---|---|
| One simulation | 0.55 ms | 40.2 ms |
| One gradient (6 parameters) | 3.15 ms, exact | 286.9 ms, finite differences |
| Fit from one starting point | 1.6 s | 17.3 s |
| Error left after the fit | 2.01 mrad, the noise that was added | 5.48 mrad |
| Fitted Coulomb friction (true 3.0) | 2.98 | 0.58 |

Measured on an Apple M5 with Julia 1.13.4, Python 3.14.2, NumPy 2.4.3 and SciPy 1.17.1,
compile time excluded. Run `benchmark/fit_julia.jl` and `benchmark/fit_scipy.py` to
repeat it.

Two things are behind the gap. Julia compiles the model, so a simulation is about 70
times faster. And SciPy has no derivative of a solved differential equation, so its
optimizer estimates the gradient by nudging each parameter, which is slower and
noisier: with SciPy's default step the optimizer did not move from its starting guess
at all, and with a tuned step it stopped early. This compares against plain SciPy. A
JAX or Numba version would be faster than that and was not tested.

## Using it on a real arm

A log is a CSV file with a header and three columns: `t` in seconds, `command` and
`angle` in radians. Samples do not have to be evenly spaced.

`hardware/log_feetech.py` records such a log from one Feetech STS servo, the motor of
the SO-100 and SO-101, over the serial bus:

```sh
python hardware/log_feetech.py --id 5 --out wrist_roll.csv          # read only, no motion
python hardware/log_feetech.py --id 5 --out wrist_roll.csv --move   # runs the test move
```

It follows the Feetech register table and the packet format of a helper that has run
on a real SO-101, but **the logger itself has not been run on hardware yet**. Try it
first on a single servo with nothing attached. It moves the joint at most 0.15 rad
either side of where it started and switches the motor off when it ends.

For a good fit:

- Start with the joint at rest.
- Log at 250 Hz or more.
- Make the steps large enough that the motor reaches its torque limit, or the limit
  and the two damping terms cannot be told apart.
- Fit a joint with a vertical axis (the base) without `gravity = true`. With it, the
  gravity terms soak up part of the gain.

## Applications

- **Sim-to-real.** Put the fitted values into MuJoCo, Isaac or your own simulator so
  that policies and controllers tested there carry over to the arm.
- **Fault finding and wear.** `drift(before, after)` compares two fits of the same
  joint and lists what moved by more than the error bars. More friction or more delay
  than last month is a joint worth opening.
- **Checking a build.** Six servos of the same type should give similar values. One
  that does not was assembled too tight, is under-powered or is faulty.
- **Controller tuning.** Choose gains on the fitted model before trying them on hardware.
- **Teaching.** A small, complete example of fitting a differential equation to data
  with exact gradients.

## Limits

- Only simulated data so far. A real servo also has gear backlash, a deadband, a
  voltage-dependent torque limit and, if configured, its own speed and acceleration
  profile. None of these is in the model.
- One joint at a time, with the other joints holding still. Coupling between joints
  shows up as a few percent of bias (the fitted values above are all slightly low).
- Parameters are relative to inertia. Absolute torques need the inertia from a CAD or
  URDF model.
- The error bars assume independent sensor noise. With coarse sampling or a rounded
  encoder signal they are too narrow; treat them as a lower bound.
- Coulomb friction is smoothed near zero speed, so sticking at rest is approximated.
- A fit takes 3 to 80 seconds for an 8 second log, most of it on joints with a gravity load.

## Roadmap

- Fit a log from a physical SO-101 and publish it with the result.
- Backlash and deadband in the model.
- All joints at once with the arm's rigid body dynamics, so the inertia is identified too.
- Export fitted values straight into a MuJoCo XML or URDF file.
- A learned friction term (a small neural network inside the equation) for what the
  physical terms miss.
- Loggers for Dynamixel servos and for LeRobot datasets.
- Registration in the Julia General registry.

## Development

```sh
git clone https://github.com/KarinaKKarinaK/ActuatorID.jl
cd ActuatorID.jl
julia --project -e 'using Pkg; Pkg.test()'
```

89 tests, about a minute. They use fixed random seeds and run on Linux and macOS with
the long-term-support and the current Julia release on every push.

| Path | What is in it |
|---|---|
| `src/` | model, fit, report, logs, drift |
| `test/` | unit tests, parameter recovery, the MuJoCo wrist joint |
| `validation/` | MuJoCo logger, its logs with true values, comparison script |
| `benchmark/` | the same fit in Julia and in SciPy |
| `hardware/` | serial logger for Feetech STS servos |
| `examples/`, `bin/` | quickstart and command line script |

See [CONTRIBUTING.md](CONTRIBUTING.md). Logs from real arms are especially welcome.

## Citing

See [CITATION.cff](CITATION.cff), or use "Cite this repository" on GitHub.

## Acknowledgements

The SO-101 simulation model used for validation is by
[TheRobotStudio](https://github.com/TheRobotStudio/SO-ARM100). The solver, automatic
differentiation and optimizer are from the [SciML](https://sciml.ai),
[JuliaDiff](https://juliadiff.org) and [JuliaNLSolvers](https://github.com/JuliaNLSolvers)
communities.

## License

[MIT](LICENSE)
