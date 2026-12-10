<div align="center">

# ActuatorID.jl

**Measure what your robot arm's motors really do, from a few seconds of logged motion.**

Fits controller gains, torque limit, friction, delay, backlash and rotor inertia of
position-controlled servos, with error bars, and writes them out for MuJoCo or URDF.

[![CI](https://github.com/KarinaKKarinaK/ActuatorID.jl/actions/workflows/ci.yml/badge.svg)](https://github.com/KarinaKKarinaK/ActuatorID.jl/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![Julia 1.10+](https://img.shields.io/badge/julia-1.10%2B-9558b2.svg)](https://julialang.org)

[Quick start](#quick-start) · [Results](#results) · [The model](#the-model) · [Real arms](#using-it-on-a-real-arm) · [Limits](#limits)

</div>

| | |
|---|---|
| **Within 2%** | gain, damping, torque limit and rotor inertia of five SO-101 arm joints, in physical units, fitted from one 10 second log of the whole arm |
| **1.1 to 1.6 mrad** | how closely MuJoCo replays that log once the fitted values are put back into it |
| **62 ms** | to fit one joint from one starting point: about 300 times faster than the same fit in SciPy, level with JAX |
| **3.6 to 1.0 mrad** | error on a joint with sticky friction, after a small neural network learns the part the physical terms miss |

All four are measured on simulated data: the official SO-101 model running in MuJoCo,
and synthetic logs. **No log from a physical arm has been fitted yet.**

## Why

A simulator moves like the textbook motor. A real joint has friction, a torque limit,
a delay and play in its gears that the textbook does not know about, so a controller
or policy that works in simulation misbehaves on the arm. ActuatorID.jl measures those
values from the arm itself, so that you can:

- **make the simulation match the arm**, by exporting the fitted values to MuJoCo or URDF
- **find a joint that has changed**, by comparing today's fit with last month's
- **check a build**: six servos of the same type should give the same numbers
- **choose controller gains** on a model that behaves like your hardware

## Quick start

Needs Julia 1.10 or newer.

```julia
using Pkg
Pkg.add(url = "https://github.com/KarinaKKarinaK/ActuatorID.jl")
```

One joint, from a CSV with the columns `t`, `command` and `angle`:

```julia
using ActuatorID

log = load_log("wrist_roll.csv")
result = fit(log.t, log.command, log.angle)     # gravity = true for a loaded joint
report("wrist_roll.html", log, result)          # a page with the numbers and the plots
```

```
FitResult: rmse 0.00201 rad, converged
  k                  179.78 ± 0.386      1/s²
  kv                 7.9027 ± 0.225      1/s
  b                  6.1195 ± 0.228      1/s
  c                  2.9762 ± 0.0297     rad/s²
  limit              60.121 ± 0.501      rad/s²
  delay            0.029884 ± 0.000135   s
```

The whole arm at once, in physical units:

```julia
arm, _ = load_arm("arm.toml")                              # links, masses, inertias
log = load_log_matrix("log.csv", names)                    # all joints in one file
result = fit_arm(arm, log.t, log.commands, log.angles; tie_armature = true)
print(mujoco_xml(names, result.servos))                    # paste into your model
```

No log yet? `julia --project examples/quickstart.jl` makes one with known values and
fits it. From a shell: `julia --project bin/fit_log.jl log.csv --report report.html`.

<p align="center"><img src="docs/report.png" width="620" alt="Report of a fit: a table of fitted parameters with standard errors, the commanded, measured and modelled joint angle over eight seconds, and the residual"></p>

## Results

Ground truth is the official SO-101 model by
[TheRobotStudio](https://github.com/TheRobotStudio/SO-ARM100) (`Simulation/SO101`, commit
`141aea7`) running in MuJoCo. A script moves the joints and records what a logger on
the real arm would see: time, commanded angle, and measured angle rounded to the 4096
counts per turn of the real encoder. The fit never sees MuJoCo's values.

### The whole arm, in physical units

All six joints moving at once for 10 seconds at 500 Hz, fitted together with the
arm's rigid body dynamics. Link masses are taken as known, so gravity gives the torque
scale and the results come out in newton metres. Difference from the true value:

| Joint | Position gain | Damping | Torque limit | Coulomb friction |
|---|---|---|---|---|
| shoulder_pan | +1.1% | -0.1% | -0.2% | +6.5% |
| shoulder_lift | +0.3% | +0.1% | -0.1% | -1.4% |
| elbow_flex | +0.0% | -0.1% | -0.1% | +1.3% |
| wrist_flex | +0.6% | -1.5% | -1.3% | +8.2% |
| wrist_roll | +0.9% | +0.0% | -0.1% | +4.2% |
| gripper | +5.1% | +6.6% | +3.4% | -19.1% |

Rotor inertia, fitted as one value for all joints: 0.0284 kg m² against a true 0.0280
(+1.6%). The gripper is worse because it runs into its joint limit, which the model
does not have. The fit takes 80 seconds.

**Round trip.** With the fitted values written back into the MuJoCo model, replaying
the same commands lands within 1.1 to 1.6 mrad RMS of the original log on every joint.

### One joint at a time

A single-joint fit needs no arm description. It gives every value relative to the
inertia the joint moves. Difference from the true value at 500 Hz:

| Joint | Gain `k` | Damping `b` | Torque limit | Coulomb friction `c` | Error left |
|---|---|---|---|---|---|
| shoulder_pan | -0.9% | -1.7% | -1.8% | +4.9% | 0.74 mrad |
| shoulder_lift | -2.7% | -2.1% | -2.6% | +12.7% | 1.89 mrad |
| elbow_flex | -3.8% | -0.8% | -2.7% | +8.4% | 1.98 mrad |
| wrist_flex | -1.4% | -2.7% | -2.6% | +1.1% | 0.53 mrad |
| wrist_roll | -0.6% | -1.8% | -1.8% | +1.5% | 0.49 mrad |

- At 100 Hz the gain, damping and torque limit stay within 5%; Coulomb friction
  degrades to within 32%.
- The encoder step is 1.5 mrad, which alone leaves 0.44 mrad of rounding noise.
- These use the motor gains of the model's `joints_properties.xml` (17.8 N m/rad).
  With the model's stock gain of 998 N m/rad the motor is at its torque limit almost
  all the time: the torque limit (within 1.3%) and damping (within 5.3%) are still
  recovered, but the gains themselves cannot be seen through the encoder and come
  out 11 to 46% off.

### Friction the physical terms miss

Real gearboxes resist most just as they start to move. A viscous and a Coulomb term
cannot describe that. `fit_friction` adds a small neural network of joint speed
inside the equation of motion and fits it together with the physical values:

| | Physical model | With learned friction |
|---|---|---|
| Error left (noise added: 1.0 mrad) | 3.58 mrad | 0.99 mrad |
| Friction curve against the true one | off by up to 30% | within 8% at every speed tested |
| A second log it was not fitted on | more than twice the error | at the noise level |

The network is odd in speed by construction, starts at zero so the fit begins from
the physical model, and is penalised so it only grows where the data demands it.
On a joint with ordinary friction it stays close to zero.

### Speed

The same model and fit written three times, on one 8 second log at 100 Hz:

| | ActuatorID.jl | JAX and Diffrax | NumPy and SciPy |
|---|---|---|---|
| One simulation | 0.48 ms | 0.47 ms | 41.2 ms |
| One gradient (6 values) | 2.35 ms, exact | 0.76 ms, exact | 300.6 ms, finite differences |
| Fit from one starting point | 62 ms | 49 ms | 18.2 s |
| Error left (noise added: 2.0 mrad) | 2.01 mrad | 2.02 mrad | 5.48 mrad |

Apple M5, Julia 1.13.4, Python 3.14.2, JAX 0.12.1, Diffrax 0.7.2, SciPy 1.18.1; compile
time excluded (JAX: about 1 s, Julia: about 5 s on first use). Scripts are in `benchmark/`.

Read this honestly: JAX is as fast, and faster on the gradient. Both differentiate
through the solver exactly, and that is what matters. SciPy cannot, so it estimates
the gradient by nudging each value: about 300 times slower here, and the fit stopped
early with the Coulomb friction badly wrong (0.58 against a true 3.0).

## The model

One joint, position controlled, as in a bus servo:

```
acceleration = clamp(k * dead(command(t - delay) - measured) - kv * speed, -limit, limit)
               - b * speed - c * sign(speed) - learned(speed)
               + gravity_sin * sin(angle) + gravity_cos * cos(angle)
```

| Value | Meaning |
|---|---|
| `k`, `kv` | position and velocity gain of the motor controller |
| `limit` | the motor's torque limit |
| `b`, `c` | viscous and Coulomb friction |
| `delay` | time from a command to the motor acting on it |
| `gravity_sin`, `gravity_cos` | gravity load on the joint |
| `deadband` | position error the controller ignores |
| `backlash` | play in the gears: the output shaft follows only once it is taken up |
| `learned` | optional neural network for friction beyond `b` and `c` |

For a whole arm the same motor model drives every joint, and recursive Newton-Euler
rigid body dynamics couple them. Those dynamics match MuJoCo's mass matrix to 1e-9
and its bias forces to 1e-8 on 40 random states of the SO-101.

**How it is fitted.** The equation is solved with a Runge-Kutta method
([OrdinaryDiffEq.jl](https://github.com/SciML/OrdinaryDiffEq.jl)), and
[ForwardDiff.jl](https://github.com/JuliaDiff/ForwardDiff.jl) carries derivatives
through the solver, so the sensitivity of every sample to every value is exact. A
Levenberg-Marquardt optimizer uses those sensitivities from five starting points.
Error bars come from the same sensitivities; a value the log cannot pin down, such
as a torque limit the motor never reached, is reported as `Inf`.

## Using it on a real arm

A log is a CSV with a header: `t` in seconds, `command` and `angle` in radians.
Samples do not have to be evenly spaced.

| Tool | What it does | Tested on |
|---|---|---|
| `hardware/log_feetech.py` | records a test move of one Feetech STS servo (SO-100, SO-101) over the serial bus | not yet run on hardware |
| `hardware/lerobot_to_csv.py` | converts one episode of a LeRobot dataset | a file in the LeRobot layout, not a downloaded dataset |

The logger moves a joint only with `--move`, by at most 0.15 rad either side of where
it started, and switches the motor off when it ends. Try it first on a single servo
with nothing attached.

For a good fit: start at rest, log at 100 Hz or more, and make the steps large enough
that the motor reaches its torque limit. LeRobot datasets are usually 30 frames per
second, which is slow for motor gains.

## Limits

- **Simulated data only so far.** A real servo also has a voltage-dependent torque
  limit, friction that grows with load and, if configured, its own speed and
  acceleration profile. None of these is in the model.
- **Backlash and deadband are checked on synthetic logs only**, not against an
  independent simulator or hardware. Backlash is modelled as play between the motor
  and a light output shaft, and is hard to observe with one encoder.
- **Whole-arm fits take link masses as known.** A joint that gravity does not load
  gets its torque scale only by sharing one rotor inertia with the others
  (`tie_armature = true`), which assumes identical motors.
- **Joint limits are not modelled.** Keep test moves away from them.
- **Error bars assume independent sensor noise.** With a rounded encoder signal they
  are too narrow; treat them as a lower bound.
- **The learned friction is only valid for speeds the log reached.**

## Related work

- [Rhoban BAM](https://github.com/Rhoban/bam) fits richer friction models (load
  dependent, Stribeck) for servos including the STS3215 on a pendulum test rig, with
  a gradient-free optimizer.
- [`mujoco.sysid`](https://github.com/google-deepmind/mujoco/tree/main/python/mujoco/sysid)
  fits MuJoCo model parameters with Gauss-Newton and finite-difference Jacobians.

ActuatorID.jl differs in using exact derivatives through the solver, in needing no
simulator or test rig, and in the learned friction term. It does not yet have BAM's
load-dependent friction or any validation on hardware.

## Development

```sh
git clone https://github.com/KarinaKKarinaK/ActuatorID.jl
cd ActuatorID.jl
julia --project -e 'using Pkg; Pkg.test()'
```

414 tests in about a minute and a half, with fixed random seeds, run on Linux and
macOS with the long-term-support and the current Julia release on every push.

| Path | What is in it |
|---|---|
| `src/` | joint model, optimizer, fits, learned friction, arm dynamics, export, report |
| `test/` | unit tests, parameter recovery, checks against MuJoCo |
| `validation/` | MuJoCo scripts, their logs with true values, and the results quoted above |
| `benchmark/` | the same fit in Julia, JAX and SciPy |
| `hardware/` | serial logger and LeRobot converter |

See [CONTRIBUTING.md](CONTRIBUTING.md). Logs from real arms are especially welcome.
To cite, see [CITATION.cff](CITATION.cff).

## Acknowledgements and license

The SO-101 model used for validation is the official one by
[TheRobotStudio](https://github.com/TheRobotStudio/SO-ARM100) (Apache-2.0); the link
data in `validation/data/arm/arm.toml` is derived from it. The solver and automatic
differentiation are from the [SciML](https://sciml.ai) and
[JuliaDiff](https://juliadiff.org) communities.

[MIT](LICENSE)
