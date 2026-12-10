<div align="center">

# ActuatorID.jl

**Differentiable system identification for robot arm actuators.**

Give it a few seconds of logged motion. It returns the gains, torque limit, friction,
delay, backlash and rotor inertia of every joint, with error bars, ready for MuJoCo or URDF.

[![CI](https://github.com/KarinaKKarinaK/ActuatorID.jl/actions/workflows/ci.yml/badge.svg)](https://github.com/KarinaKKarinaK/ActuatorID.jl/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![Julia 1.10+](https://img.shields.io/badge/julia-1.10%2B-9558b2.svg)](https://julialang.org)

[Install](#install) · [Usage](#usage) · [Results](#results) · [The model](#the-model) · [Real arms](#real-arms) · [References](docs/REFERENCES.md)

</div>

| | |
|---|---|
| **Within 1.1%** | gain, damping, torque limit and rotor inertia of all six SO-101 joints, in physical units, and Coulomb friction within 2%, from two short logs |
| **0.5 to 0.8 mrad** | how closely MuJoCo replays the log with the fitted values put back in |
| **15 s** | whole-arm fit of one log, against 45 s for `mujoco.sysid` from the same start on the same log |
| **34 ms** | to fit one joint: faster than the same fit in JAX (51 ms) and 500 times faster than SciPy (18 s) |
| **3.6 to 1.0 mrad** | error on a joint with sticky friction, once a small neural network learns what the physics misses |

> **Status.** Every number here comes from simulated data: robot models running in
> MuJoCo (the official SO-101, the Koch arm and nine more), and synthetic logs. No log from a physical arm has been
> fitted yet, and the hardware loggers have not been run on hardware.

<p align="center"><img src="docs/explore.png" width="760" alt="Interactive page: commanded, measured and modelled joint angle over eight seconds, with one slider per parameter and the RMS error"></p>

## Why

A simulator moves like the textbook motor. A real joint has friction, a torque limit,
a delay and play in its gears, so a controller or policy that works in simulation
misbehaves on the arm. ActuatorID.jl measures those values from the arm itself:

- **Sim-to-real.** Export the fitted values to MuJoCo or URDF so the simulated arm moves like yours.
- **Fault finding.** Compare today's fit with last month's and see which joint changed.
- **Build checks.** Six servos of one type should give the same numbers.
- **Controller tuning.** Choose gains on a model that behaves like your hardware.

## Install

Needs Julia 1.10 or newer.

```julia
using Pkg
Pkg.add(url = "https://github.com/KarinaKKarinaK/ActuatorID.jl")
```

## Usage

**One command**, from a log to values, reports and simulator files:

```sh
julia --project bin/identify.jl wrist_roll.csv --out results                    # one joint
julia --project bin/identify.jl log.csv --arm arm.toml --out results            # a whole arm
```

**One joint** from Julia. The log is a CSV with the columns `t`, `command` and `angle`:

```julia
using ActuatorID

log = load_log("wrist_roll.csv")
result = fit(log.t, log.command, log.angle; hold = true)   # gravity = true for a loaded joint
report("report.html", log, result)              # numbers and plots
explore("explore.html", log, result)            # sliders, in any browser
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

**A whole arm**, in physical units:

```julia
arm, joints = load_arm("arm.toml")                      # links, masses, inertias
log = load_log_matrix("log.csv", names)                 # all joints in one file
result = fit_arm(arm, log.t, log.commands, log.angles; tie_armature = true, hold = true,
                 solver = :semi_implicit)
print(mujoco_xml(names, result.servos))                 # paste into your model
```

**Several logs together.** Fast steps pin down gains and the torque limit, slow moves
pin down friction. Both `fit` and `fit_arm` take a vector of logs:

```julia
result = fit([load_log("steps.csv"), load_log("slow.csv")]; hold = true)
result = fit_arm(arm, [fast, slow]; tie_armature = true, hold = true, solver = :semi_implicit)
```

**More**

| Function | What it does |
|---|---|
| `fit_friction` | adds a learned friction term to a fit |
| `design_signal` | finds the test move that tells the most about a joint |
| `drift` | lists what changed between two fits of the same joint |
| `explore_live` | the slider view as a native window, running the full model (`using GLMakie` first) |
| `mujoco_xml`, `urdf_xml`, `save_servos` | export |

No log yet? `julia --project examples/quickstart.jl` makes one with known values and fits it.

## Results

Ground truth is a robot model running in MuJoCo. A script moves the joints and records
what a logger on the real arm would see: time, commanded angle, and measured angle
rounded to the 4096 counts per turn of the real encoder. The fit never sees MuJoCo's values.

### Whole arm: SO-101

The official model by [TheRobotStudio](https://github.com/TheRobotStudio/SO-ARM100). All
six joints move at once and are fitted together with the arm's rigid body dynamics.
Link masses are taken as known, so gravity gives the torque scale and the results are
in newton metres. Two logs at 500 Hz are fitted together: 10 seconds of fast moves and
16 seconds of slow ones. Difference from the true value:

| Joint | Position gain | Damping | Torque limit | Coulomb friction | Friction, fast log only |
|---|---|---|---|---|---|
| shoulder_pan | +0.4% | -0.5% | -0.6% | +1.9% | +4.9% |
| shoulder_lift | +0.1% | -0.4% | -0.3% | -0.2% | +1.7% |
| elbow_flex | +0.0% | -0.7% | -0.3% | -0.0% | +3.3% |
| wrist_flex | +0.1% | -1.0% | -1.1% | +1.4% | +7.3% |
| wrist_roll | +0.3% | -0.6% | -0.6% | -1.3% | -4.3% |
| gripper | -0.1% | -1.0% | -0.6% | -0.5% | +5.5% |

Rotor inertia, one value for all joints: -0.3% from the true 0.028 kg m².
**Round trip:** with the fitted values written back into MuJoCo, replaying the commands
lands within 0.5 to 0.8 mrad RMS of the original log; the encoder's rounding alone
leaves 0.44 mrad.

**Time.** The starting guess from single-joint fits takes 42 s. The whole-arm fit then
takes 15 s for the fast log and 31 s for both. The previous release needed 245 s for
the fast log alone. The difference is a fixed-step integrator that treats velocity
terms implicitly (`solver = :semi_implicit`): one simulation of the arm takes 12 ms
instead of 234 ms. The mass matrix now comes from the composite rigid body algorithm,
0.25 us instead of 1.33 us.

### Head-to-head with `mujoco.sysid`

MuJoCo's own identification tool on the same fast log, from the same starting guess,
fitting the same 25 values (`benchmark/mujoco_sysid.py`, MuJoCo 3.10):

| | ActuatorID.jl | `mujoco.sysid` |
|---|---|---|
| Fit time | 15 s | 45 s |
| Position gain | within 0.4% | within 1.0% |
| Damping | within 1.2% | within 2.7% |
| Torque limit | within 1.1% | within 0.3% |
| Coulomb friction | 1.7 to 7.3% off | 0.5 to 3.1% off on five joints, -96% on one |
| Rotor inertia | -0.2% | -0.2% |

The comparison favours `mujoco.sysid`: the log was made by MuJoCo with the same time
step, so its model can reproduce the data exactly, while ActuatorID.jl uses its own
dynamics and a smoothed friction model. No comparison with BAM was run: it fits logs
from its own pendulum test rig, which do not exist for this arm.

### Whole arm: Koch

A second arm with different links and motors, the Koch low-cost arm from
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie). Its model has
heavy rotors and light links, so gravity is too weak to give the torque scale; the
rotor inertia is given as known instead.

| | All six joints |
|---|---|
| Position gain | within 0.8% |
| Velocity gain | within 0.5% |
| Torque limit, on the three joints that reach it | within 0.2% |
| Coulomb friction | 0.4 to 5.0% high (13 to 36% from the fast log alone) |
| Error left | 0.5 to 0.7 mrad |
| Fit time, two logs | 21 s after a 50 s starting guess |

### More arms

The rigid body dynamics are checked against MuJoCo on eleven arms: besides the two
above, the SO-100, Franka Panda and FR3, UR5e, KUKA iiwa 14, xArm7, Lite6, Kinova Gen3
and Unitree Z1, all from MuJoCo Menagerie. Mass matrix and bias forces agree to a
relative 1e-8 on 40 random states of each.

With the semi-implicit integrator a whole-arm fit of any of them takes 15 to 90
seconds, where the explicit solver needed many minutes for the stiff industrial arms.
What the fits recover differs:

- **SO-100:** position gain within 4.0%, velocity gain within 2.4%, torque limit within
  4.6%, rotor inertia within 4.3%, in 15 s. Friction is not recovered from this log.
- **Franka Panda and FR3, UR5e, iiwa 14, Gen3, xArm7, Lite6, Z1:** the fitted model replays
  the log to within 0.4 to 2.0 mrad on all but the xArm7 and the Z1 (up to 18 and 49 mrad), but the individual motor
  values are not recovered. These motors follow their commands so closely that the test
  move does not separate gain, damping and inertia; most values are reported as not
  determined, and the rest are off by a factor of two or more. A test move designed for
  stiff motors is future work.

The full table is in [validation/results/zoo.md](validation/results/zoo.md).

### One joint at a time

A single-joint fit needs no arm description and gives values relative to the inertia
the joint moves. SO-101 at 500 Hz, difference from the true value:

| Joint | Gain | Damping | Torque limit | Coulomb friction | Error left |
|---|---|---|---|---|---|
| shoulder_pan | -1.4% | -1.9% | -1.8% | +1.1% | 0.67 mrad |
| shoulder_lift | -2.2% | -0.4% | -1.5% | +2.0% | 2.56 mrad |
| elbow_flex | -3.1% | -0.4% | -2.2% | -9.0% | 2.67 mrad |
| wrist_flex | -1.2% | -1.1% | -1.3% | -7.6% | 0.69 mrad |
| wrist_roll | -1.1% | -1.5% | -1.4% | -4.3% | 0.48 mrad |

At 100 Hz gain, damping and torque limit stay within 4%. The encoder step of 1.5 mrad
alone leaves 0.44 mrad of rounding noise. These use the 17.8 N m/rad gain of the
model's `joints_properties.xml`. With its stock gain of 998 N m/rad the motor is at its
limit almost all the time: torque limit and damping are still recovered within 1.2%,
but the gain itself is hard to see through the encoder (12 to 15% high on four joints,
not determined on the fifth).

### Learned friction

Real gearboxes resist most just as they start to move, which a viscous and a Coulomb
term cannot describe. `fit_friction` puts a small neural network of joint speed inside
the equation of motion and fits it together with the physical values:

| | Physical model | With learned friction |
|---|---|---|
| Error left (noise added: 1.0 mrad) | 3.58 mrad | 0.99 mrad |
| Friction curve against the true one | off by up to 30% | within 8% at every speed tested |
| A second log it was not fitted on | more than twice the error | at the noise level |

### A designed test move

How well a log pins down the parameters depends on the motion in it. `design_signal`
searches for the most informative move of the same size and length. On a soft joint
the worst-known parameter goes from ±3.7% to ±0.7%.

### Speed

The same model and fit written three times, on one 8 second log at 100 Hz:

| | ActuatorID.jl | JAX and Diffrax | NumPy and SciPy |
|---|---|---|---|
| One simulation | 0.42 ms | 0.47 ms | 41.2 ms |
| One gradient (6 values) | 1.90 ms, exact | 0.75 ms, exact | 300.6 ms, finite differences |
| Fit from one starting point | 34 ms | 51 ms | 18.2 s |
| Error left (noise added: 2.0 mrad) | 2.01 mrad | 2.02 mrad | 5.48 mrad |

Apple M5, Julia 1.13.4, Python 3.14.2, JAX 0.12.1, Diffrax 0.7.2, SciPy 1.18.1; compile
time excluded. Scripts are in `benchmark/`. JAX is faster on a single gradient. The fit
is faster here because it is solved as a least squares problem: Levenberg-Marquardt
needs 27 simulations where the JAX version, driven by SciPy's L-BFGS, needs 33
gradients. A least squares solver in JAX would narrow that gap. SciPy alone has no
derivative of a solved differential equation, so it is slow and stops early.

## The model

One joint, position controlled, as in a bus servo:

```
motor        = clamp(k * dead(target - measured) - kv * speed, -limit, limit)
acceleration = motor - b * speed - (c + load_friction * |motor|) * sign(speed) - learned(speed)
               + gravity_sin * sin(angle) + gravity_cos * cos(angle)
```

| Value | Meaning |
|---|---|
| `k`, `kv` | position and velocity gain of the motor controller |
| `limit` | the motor's torque limit |
| `b`, `c` | viscous and Coulomb friction |
| `load_friction` | extra friction per unit of motor torque, as in a loaded gearbox |
| `delay` | time from a command to the motor acting on it |
| `gravity_sin`, `gravity_cos` | gravity load on the joint |
| `deadband` | position error the controller ignores |
| `backlash` | play in the gears: the output shaft follows only once it is taken up |
| `profile_acceleration`, `profile_speed` | the motion profile some servos apply to a new target |
| `learned` | optional neural network for friction beyond the terms above |

For a whole arm the same motor drives every joint and rigid body dynamics couple them
(recursive Newton-Euler for the bias forces, composite rigid body for the mass matrix). Those dynamics match MuJoCo's mass matrix to 1e-9 and its
bias forces to 1e-8 on 40 random states of the SO-101, and to the same relative
precision on ten other arms, among them the Franka Panda and FR3, UR5e, KUKA iiwa 14,
xArm7 and Kinova Gen3.

**How it is fitted.** The equation is solved with a Runge-Kutta method, or for a whole
arm optionally with fixed semi-implicit steps as physics engines take them, and
[ForwardDiff.jl](https://github.com/JuliaDiff/ForwardDiff.jl) carries derivatives through
the solver, so the sensitivity of every sample to every value is exact. A
Levenberg-Marquardt optimizer uses those sensitivities from five starting points, in
parallel when Julia has several threads. Error bars come from the same sensitivities
and from how long the residual stays correlated;
a value the log cannot pin down, such as a torque limit the motor never reached, is
reported as `Inf`.

<p align="center"><img src="docs/report.png" width="560" alt="Report of a fit: table of fitted parameters with standard errors, measured and modelled joint angle, and the residual"></p>

## Real arms

| Tool | What it does | Tested on |
|---|---|---|
| `hardware/log_feetech.py` | records a test move of one Feetech STS servo (SO-100, SO-101) | not yet run on hardware |
| `hardware/log_dynamixel.py` | the same for Dynamixel X-series servos (Koch, WidowX) | not yet run on hardware |
| `hardware/lerobot_to_csv.py` | converts one episode of a LeRobot dataset | a file in the LeRobot layout |

The loggers move a joint only with `--move`, by at most 0.15 rad either side of where
it started, and switch the motor off when they end. Try one first on a single servo
with nothing attached.

For a good fit: start at rest, log at 100 Hz or more, keep clear of the joint limits,
and make the steps large enough that the motor reaches its torque limit. LeRobot
datasets are usually 30 frames per second, which is slow for motor gains.

## Limits

- **Industrial arms fit fast but not yet accurately.** See [More arms](#more-arms).
- **Simulated data only so far.** A real servo also has a voltage-dependent torque
  limit and temperature effects that are not in the model.
- **Backlash, deadband, load-dependent friction and the motion profile are checked on
  synthetic logs only.** MuJoCo has none of them to compare with.
- **Whole-arm fits take link masses as known.** Where gravity is too weak to give the
  torque scale, the rotor inertia has to be given, as on the Koch arm.
- **Joint limits are not modelled.** Keep test moves away from them.
- **Coulomb friction needs a slow log.** From fast moves alone it is often 5% off or
  more; its whole effect on the SO-101 is about two encoder counts. Adding a log of
  slow moves brings it within 2% on the whole arm.
- **Error bars are still too narrow.** They account for residuals that stay correlated
  from sample to sample (Newey and West 1987), which makes them 4 to 9 times wider than
  the textbook ones on the SO-101 joints. Even so, only 7 of 20 true values lie within
  three of them: what is left is a small systematic error of the model, not noise.
- **The learned friction is only valid for speeds the log reached.**

## Related work

- [Rhoban BAM](https://github.com/Rhoban/bam) fits rich friction models for servos,
  including the STS3215, on a pendulum test rig with a gradient-free optimizer.
- [`mujoco.sysid`](https://github.com/google-deepmind/mujoco/tree/main/python/mujoco/sysid)
  fits MuJoCo model parameters with Gauss-Newton and finite-difference Jacobians.
  A head-to-head on the SO-101 is in [Results](#head-to-head-with-mujocosysid).

ActuatorID.jl differs in four ways: exact derivatives through the solver, no simulator
or test rig needed to fit, error bars that say when a value cannot be measured, and a
learned friction term. It does not yet have any validation on hardware. The papers
behind each method are listed in [docs/REFERENCES.md](docs/REFERENCES.md).

## Development

```sh
git clone https://github.com/KarinaKKarinaK/ActuatorID.jl
cd ActuatorID.jl
julia --project -e 'using Pkg; Pkg.test()'
```

1357 tests in under two minutes, with fixed random seeds, run on Linux and
macOS with the long-term-support and the current Julia release on every push.

| Path | What is in it |
|---|---|
| `src/` | joint model, optimizer, fits, learned friction, arm dynamics, export, reports |
| `ext/` | the native explorer, loaded with Makie |
| `test/` | unit tests, parameter recovery, checks against MuJoCo |
| `validation/` | MuJoCo scripts, their logs with true values, and the results quoted above |
| `benchmark/` | the same fit in Julia, JAX and SciPy |
| `hardware/` | serial loggers and the LeRobot converter |

See [CONTRIBUTING.md](CONTRIBUTING.md). Logs from real arms are especially welcome.
To cite, see [CITATION.cff](CITATION.cff).

## Acknowledgements and license

Validation uses the official SO-101 model by
[TheRobotStudio](https://github.com/TheRobotStudio/SO-ARM100) and the Koch arm from
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), both Apache-2.0;
the link data in `validation/data/*/arm.toml` is derived from them. The solver and
automatic differentiation are from the [SciML](https://sciml.ai) and
[JuliaDiff](https://juliadiff.org) communities.

[MIT](LICENSE)
