<div align="center">

# ActuatorID.jl

**Make your simulated robot arm move like the real one.**

Give it logged motion of your arm, from a LeRobot dataset or a minute of test moves.
It returns the gains, torque limit, friction, delay and rotor inertia of every joint,
with error bars, ready for MuJoCo or URDF. Measured values for the SO-101 are included.

[![CI](https://github.com/KarinaKKarinaK/ActuatorID.jl/actions/workflows/ci.yml/badge.svg)](https://github.com/KarinaKKarinaK/ActuatorID.jl/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![Julia 1.10+](https://img.shields.io/badge/julia-1.10%2B-9558b2.svg)](https://julialang.org)
[![PyPI](https://img.shields.io/pypi/v/actuatorid.svg)](https://pypi.org/project/actuatorid/)
[![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/KarinaKKarinaK/ActuatorID.jl/blob/main/notebooks/quickstart.ipynb)

[Quick start](#quick-start) · [Install](#install) · [Usage](#usage) · [Results](#results) · [Real arm](docs/RESULTS_REAL.md) · [Simulation](docs/RESULTS_SIM.md) · [The model](#the-model) · [Real arms](#real-arms) · [References](docs/REFERENCES.md)

</div>

| | |
|---|---|
| **51 to 8 mrad** | error of the official SO-101 MuJoCo model against a real arm, before and after calibration, on 38 logs in three poses recorded a day after the fit |
| **39 to 5 mrad** | the same on natural motion: a leader arm moved by hand, five runs in no fit (the fit saw a sixth such run), with the servos' acceleration limit in the model |
| **16.9 to 3.8 mrad** | tracking error of a real SO-101 following a path, commands designed in the stock model and in the calibrated one |
| **4.3 against 6.3 to 6.4** | the same test from one `--record` command, against `mujoco.sysid` fitted on the same logs; on a second arm 11.6 to 12.5 against 13.3 to 14.7. Ahead in all twelve rounds |
| **Two real arms** | follower and leader, different gearboxes: 3 to 8 times less simulation error than the stock model on both |
| **One command** | from the arm, or your logs, to calibrated MuJoCo, Isaac Lab and mjlab files: `actuatorid-calibrate --record /dev/ttyACM0 --out my_arm` |
| **Within 1.1%** | in simulation, where the truth is known: gain, damping, torque limit and rotor inertia of all six SO-101 joints, from two short logs |
| **13 times faster than BAM** | on BAM's pendulum benchmark, simulated: 4.5 s against 58 s on one core, with the same accuracy, at the 0.44 mrad the encoder's rounding leaves |

> **Status.** Tested on a real SO-101 follower and leader from 2026-12-10 to 2026-12-14:
> over 500 recordings in the repository, every result on logs the fit never saw. Numbers from
> robot models running in MuJoCo are marked as simulated.

## Quick start

**Calibrate your own SO-100 or SO-101, in one command.** Every arm needs its own fit: our
follower's values on our leader arm barely beat the stock model (41 against 45 mrad).

```sh
pip install "actuatorid[arm]"
actuatorid-calibrate --record /dev/ttyACM0 --out my_arm --model so101_new_calib.xml
```

`--record` is new in 0.15. On our follower: 4.4 mrad of error on the log it kept out, against 79
between the commands and the arm. Keep a hand on the power switch the first time.
`so101_new_calib.xml` is the official model, from the
[SO-ARM100 repository](https://github.com/TheRobotStudio/SO-ARM100) (`Simulation/SO101`).

The arm moves around three poses for about three minutes (it stays inside each servo's
stored limits, stops if a joint is held back, and always goes home and switches off). Then
it fits, scores a log it kept out, and writes `my_arm.toml`, `my_arm_model.xml` (the
calibrated MuJoCo model), `my_arm_isaaclab.py` and `my_arm_mjlab.py`. The first run
installs Julia, about five minutes once. Already have logs? `actuatorid-calibrate a.csv b.csv
... --out my_arm`. Post your before and after numbers in a
[results issue](https://github.com/KarinaKKarinaK/ActuatorID.jl/issues/new?template=results.yml);
the [guide](docs/CALIBRATE.md) has the details.

**Using an SO-100 or SO-101 in MuJoCo, nothing to record?** Use values measured on a real arm. Plain
Python, no Julia, nothing to record:

```sh
pip install "actuatorid[mujoco]"
```

```python
import mujoco
from actuatorid.sim import calibrated_model, prime

model, _ = calibrated_model("so101_new_calib.xml")   # the official model, real-arm actuator values and delays
data = mujoco.MjData(model)
data.ctrl[:] = first_command                         # e.g. the start pose
prime(model, data)                                   # after every reset: fill the delay buffers with it
```

The delay goes in as MuJoCo's own actuator `delay` (MuJoCo 3.5 and newer). On older
versions `calibrated_model` returns the delays for `DelayedCommands` instead.

Six more arms ship as presets, fitted on other people's public LeRobot datasets:
`calibrated_model(xml, "so101_rebeldot")`, and `presets()` lists them
([how well each fits](hardware/results/presets.md)).

**Have your own arm, or a LeRobot dataset of it?** Fit its values in one command. The
first fit installs Julia, about five minutes once:

```sh
pip install "actuatorid[lerobot]"
actuatorid-lerobot file-000.parquet --units normalized --range-deg 200 --out my_arm --model so101_new_calib.xml
```

It fits all episodes but the last, prints the error on the last one, and writes
`my_arm_model.xml`, a calibrated copy of the model with the delays in it.
[Try both in Colab](https://colab.research.google.com/github/KarinaKKarinaK/ActuatorID.jl/blob/main/notebooks/quickstart.ipynb), about ten minutes, no install: paste the name of your own LeRobot dataset into the form to fit your arm.

**Both tools on the same six logs** ([table](hardware/results/compare_6logs.md)), scored on
held-out logs in MuJoCo, mrad: follower stock 47.3, `mujoco.sysid` 8.0, ActuatorID.jl **5.2**;
leader stock 42.3, `mujoco.sysid` 11.0, ActuatorID.jl **10.5**, close to a tie.

**How well `actuatorid-calibrate` works.** It picks the servos' acceleration limit on the
fitted logs, fits all logs but the last and scores the last against no model. On our leader
arm, six logs over three poses: 59.0 mrad with no model, 9.6 fitted, on a seventh log. Vary
the logs: six over three poses beat three at one pose by 13 to 31% on both arms
([table](hardware/results/more_logs.md)). A fit made on a cold arm holds as it warms
([drift test](hardware/results/so101_drift.md)).

**Training in Isaac Lab, mjlab, or with domain randomization?** The same values, without Julia:

```sh
actuatorid-export isaaclab my_arm.toml --dt 0.005 > my_arm_actuators.py   # one DelayedPDActuatorCfg per joint
actuatorid-export isaaclab my_arm.toml --kind delayed_implicit             # or PD in the solver; or --kind bam
actuatorid-export mjlab my_arm.toml --dt 0.005 > my_arm_mjlab.py           # mjlab, delay as its command lag
```

```python
from actuatorid.export import load_ranges, sample, set_values
delays = set_values(model, sample(load_ranges(), rng))   # at each reset: a draw from the range real SO-101 fits span
```

The shipped ranges span three fits of one real arm: step moves, teleoperation and a
250 g payload. `actuatorid-export ranges a.toml b.toml ...` makes them from your own fits.

**Recording again weeks later?** `actuatorid-lerobot new.parquet ... --check my_arm.toml`
replays the new episodes with the saved values and flags any joint whose error grew by
more than half: a worn servo, a loose horn or a changed calibration. Given values from
another user's arm, it flagged three of five joints at 3 to 24 times their error.

**Who it is for:** people training policies or controllers in simulation for low-cost
arms (SO-100, SO-101, Koch) who need them to work on the real arm; researchers who
need measured actuator values with error bars; builders who want to check their servos.

## Results

<p align="center"><img src="docs/so101_replay.gif" width="760" alt="Animated: eight seconds of a real SO-101 wrist roll following a hand-held leader arm, with the official MuJoCo model, which moves too early and overshoots, and the calibrated model, which stays on the real line"></p>

A real SO-101 following a leader arm moved by hand, replayed in MuJoCo: the 8 seconds of this run where the official model is furthest off. This run is in no fit.

<p align="center"><img src="docs/scoreboard.png" width="860" alt="Bar charts. Left: error against the real arm on three tests, official model 50.9, 40.5 and 35.7 mrad, mujoco.sysid 12.9 and 8.0, mujoco.sysid fitting its own delay 9.1, 7.3 and 11.4, mujoco.sysid given our delays 9.1, 7.2 and 10.5, ActuatorID.jl 8.3, 6.2 and 8.6. Right: BAM's simulated pendulum rig, BAM 0.50 mrad in 58 s with 3000 trials and 2.60 mrad in 20 s with 1000, ActuatorID.jl 0.49 mrad in 4.5 s"></p>

Error of the simulated arm against the real one in MuJoCo, all joints, mrad RMS, on logs
kept out of every fit:

| Test on a real SO-101 | Official model | ActuatorID.jl | `mujoco.sysid` | `mujoco.sysid`, fitting its own delay | `mujoco.sysid`, given our delays |
|---|---|---|---|---|---|
| Step moves, 38 logs, three poses, a day after the fit | 50.9 | 8.3 | 12.9 | 9.1 | 9.1 |
| Leader arm moved by hand, 5 runs | 40.5 | 6.2 | 8.0 | 7.3 | 7.2 |
| 250 g in the gripper, 3 logs, both fitted with payload logs | 35.7 | 8.6 | not run | 11.4 | 10.5 |

**Control on the real arm** ([session](hardware/results/so101_final_session.md)). Commands
designed in MuJoCo with each set of values, played on the real SO-101, error to the
reference path in mrad, 3 runs each:

| Commands designed with | Fitted on | Real arm |
|---|---|---|
| stock model | nothing | 16.9 |
| `mujoco.sysid`, own delay / given our delays | the same two logs | 6.1 / 5.1 |
| ActuatorID.jl | the same two logs | 5.3 |
| ActuatorID.jl with the acceleration limit | more logs (steps, hand moves) | **3.5** |
| ActuatorID.jl, `actuatorid-calibrate` | six logs over three poses | **3.8** |

Calibration cuts the real arm's tracking error from 16.9 to 3.5 to 3.8 mrad. Against
`mujoco.sysid` it is a tie on the same two logs.

**Against other tools, on two real arms.** Commands designed with each tool's values, played
in turns with ours in one session, on two paths, three rounds each
([every round](hardware/results/head_to_head.md)), mrad:

| Arm | Commands designed with | First path | Second path | ActuatorID.jl in the same rounds |
|---|---|---|---|---|
| Follower | `mujoco.sysid`, the same `--record` logs, own delay | 6.4 | 6.3 | **4.3** and **4.3** |
| Follower | [BAM](https://github.com/Rhoban/bam), its published values for this servo, nothing fitted | 4.9 | 5.4 | **4.3** and **4.0** |
| Leader | `mujoco.sysid`, the same `--record` logs, own delay | 14.7 | 13.3 | **12.5** and **11.6** |

Ours is what `actuatorid-calibrate --record` wrote, unchanged, and it is ahead in all
eighteen rounds. BAM is the closest and needs no recording, but it has values for one gearbox of
this servo, and on the elbow it is ahead of us (5.0 against 5.6 and 6.3). On six older logs with
the same motions for both tools: 3.7 and 3.8 for ours, 7.1 and 6.7 for `mujoco.sysid`
([runs](hardware/results/so101_two_paths.md)).

A feedback policy trained in the
calibrated model tracks to 6.4 on the real arm, against 9.1 trained in the model of
`mujoco.sysid` from the same logs and 25.7 in the stock model
([three runs each](hardware/results/so101_learned_policy_both_tools.md)). A policy trained
on six other people's arms oscillated on ours; `hardware/check_policy.py` flags such
policies in simulation before they reach the arm.

**A second robot: the SO-101 leader arm**, with lighter, mixed gearboxes. Fitted the same
way on two of its logs, scored on the other 19 in MuJoCo, mrad: stock model 44.4,
`mujoco.sysid` with its own delay 17.3, ActuatorID.jl **13.7**. The follower's values on the
leader give 41.4, so every arm needs its own fit. In these logs `fit_acceleration` finds
no acceleration limit on the leader ([fit](hardware/results/so101leader_fit.md),
[comparison](hardware/results/so101leader_compare.md)). Fitted on three logs both tools improve
(12.8 against 15.3). On the real leader the
margin over `mujoco.sysid` is smaller than on the follower. With both fitted on ten earlier
logs, recorded with another acceleration setting than the runs, ours was ahead on one path
and level on the other. Most of what
is left is the elbow, whose motor runs hot holding the arm up; at 57 °C its error doubled, whatever the tool
([runs](hardware/results/so101leader_head_to_head.md)). The leader cannot carry 50 to 100 g.

**With the servos' acceleration limit.** The SO-101's servos do not jump to a new command:
they ramp toward it at about 39 rad/s². Put in front of the motors (`acceleration = 39.0` in
`fit_arm` and `simulate_arm`, `FirmwareRamp` in Python), it is the largest single gain since
the delay. The real arm repeats a move to 2.5 mrad from one day to the next, so nearly all
of the error left is in the model, not noise. Same logs, same MuJoCo replay
([table](hardware/results/so101_compare_mujoco.md), `hardware/compare_mujoco.py`):

| Values | Step moves, 21 logs of the second day | Leader arm moved by hand, 5 runs | 250 g, 3 logs |
|---|---|---|---|
| Official model | 53.7 | 38.6 | 35.2 |
| `mujoco.sysid`, best variant | 10.2 | 7.3 | 10.4 |
| ActuatorID.jl 0.13 | 9.6 | 6.1 | 8.5 |
| ActuatorID.jl with the ramp | **9.0** | **4.6** | **7.3** |
| with the ramp, fitted with `solver = :stick_slip` | 8.0 | 4.5 | 9.1 |

How 39 was found, in full: a grid of values was scored on the held-out logs above (39 and 40
came out best), so those logs helped pick it. A recording made afterwards and in no fit
settles it: replaying one step log on the arm, the ramp takes the error from 7.5 to 4.9 mrad
([check](hardware/results/so101_ramp_check.md)). The limit is the one the servos' registers
give, and it depends on them: record an arm with the Acceleration it will run with
([registers](hardware/results/acceleration_registers.md)). `mujoco.sysid` has no
such ramp; given ramped commands it would likely gain too (not tried). Fits in the package's simulator: [so101_firmware_ramp.md](hardware/results/so101_firmware_ramp.md).

- Each tool gets the same training logs and the same start, and is scored by the same
  MuJoCo replay. Each tool's column shows its best variant on that row (fitted on step
  logs only, or with a teleoperation run added). One set of values for both rows gives
  8.6 and 6.2 here, 12.9 and 8.0 for `mujoco.sysid`, 11.6 and 10.2 given our delays.
- Most of the difference to `mujoco.sysid` is the command delay. Set up as usual it fits
  none; its `SignalTransform` can fit one on the predicted angles (`hardware/sysid_so101.py
  ... fit`), and then it comes within about 1 mrad on the empty arm and 3 mrad with the
  payload. Its delays come out longer than ours on the shoulder lift and elbow (60 to 66
  against 35 to 37 ms, and 43 against 21 to 32 ms). Handed the delays fitted here instead, it is
  about as close.
- Log by log ([table](hardware/results/so101_paired.md)): on the 42 step logs of the
  second day ours is closer than `mujoco.sysid` on every log, and closer than
  `mujoco.sysid` given our delays on 35 of 42, by 0.8 mrad (95% interval 0.5 to 1.1).
  About half an encoder count: real, but small.
- Where we lose: on hand-moved motion, our values from step logs alone are 0.2 mrad
  behind `mujoco.sysid` given our delays, on all five runs; with one teleoperation run
  in the fit we are ahead on all five. With both fitted on the empty arm only, `mujoco.sysid` given our delays
  predicts the 250 g logs better, 14.1 against 15.6 mrad.
- The second row uses fits that saw one teleoperated run; the third uses fits that saw
  two logs with the payload, with the payload placed in the simulation, and is over the
  five joints that move.
- **Other people's arms**, through five public LeRobot datasets from five Hugging Face
  users ([results](hardware/results/lerobot_community.md)): on an episode kept out, the
  fit removes 55 to 88% of the error of a simulator without an actuator model, on every
  arm joint of every dataset. Their angles are nominal (the datasets do not give the
  joint ranges), and that baseline is weaker than the official MuJoCo model.
- One follower and one leader arm measured directly. The elbow is the weakest joint, about
  13 mrad on step moves, and one gain and one force range per joint do not cover every
  load. See [Limits](#limits).

Everything measured on the arm, with the scripts that reproduce it, is in
[docs/RESULTS_REAL.md](docs/RESULTS_REAL.md): single joints, the whole arm, the next
day, natural motion, payloads, the servos' own drive signal, the leader arm and a
public LeRobot dataset.

In simulation, where the true values are known, the fit recovers gain, damping, torque
limit and rotor inertia of all six SO-101 joints within 1.1% and Coulomb friction
within 2%. On BAM's pendulum rig both tools predict unseen moves to within 0.06 mrad
of the encoder's rounding; ActuatorID.jl takes 4.5 s on one core, BAM 58 s. That rig is
simulated in MuJoCo, whose way of stepping `solver = :stick_slip` copies, so it favours
us. Compared with `mujoco.sysid`, BAM, JAX and SciPy:
[docs/RESULTS_SIM.md](docs/RESULTS_SIM.md).

## Why

A simulator moves like the textbook motor. A real joint has friction, a torque limit,
a delay and play in its gears, so a controller or policy that works in simulation
misbehaves on the arm. The official SO-101 model, for example, has no delay where the
real servos react about 10 to 35 ms late, and a gain that makes it overshoot where the real
joint settles smoothly. ActuatorID.jl measures those values from the arm itself:

- **Sim-to-real.** Calibrate the simulator before training, so a policy meets the same lag and limits it will have on the robot.
- **Fault finding.** Compare today's fit with last month's and see which joint changed (`drift`).
- **Build checks.** Six servos of one type should give the same numbers.
- **Controller tuning.** Choose gains on a model that behaves like your hardware.

## Install

Python ([python/](python)). Using fitted values needs only Python; fitting runs in
Julia, which the package installs on the first fit (about five minutes once, then a
few seconds to start):

```sh
pip install actuatorid               # fitting; add [mujoco] or [lerobot] for those parts
```

```python
import actuatorid
log = actuatorid.load_log("wrist_roll.csv")            # columns t, command, angle
result = actuatorid.fit(log, stiff=True)               # a Feetech or Dynamixel servo
predicted = actuatorid.simulate(result, log["t"], log["command"], angle0=log["angle"][0])
arm = actuatorid.fit_arm("arm.toml", [arm_log], start)  # whole arm; arm["mujoco_xml"] goes into the model
```

Julia, 1.10 or newer:

```julia
using Pkg
Pkg.add("ActuatorID")       # from the General registry; until it is listed there:
Pkg.add(url = "https://github.com/KarinaKKarinaK/ActuatorID.jl")
```

## Usage

<p align="center"><img src="docs/explore.png" width="760" alt="Interactive page: commanded, measured and modelled joint angle over eight seconds, with one slider per parameter and the RMS error"></p>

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

**A real hobby servo** (Feetech, Dynamixel) has a stiff controller of its own. Fit what
its position log holds, the time constant, acceleration limit, top speed, delay and deadband:

```julia
result = fit(log.t, log.command, log.angle; stiff = true, hold = true)
time_constant(result)                           # seconds, with its error bar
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

# a minute of teleoperation: cut into 10 s windows, fitted in parallel (start Julia with -t auto)
result = fit_arm(arm, [fast, teleoperation]; tie_armature = true, hold = true, solver = :semi_implicit, window = 10.0)

# logs recorded while holding a known mass pin the position gain
loaded = with_payload(arm, 0.25; link = 5, at = [0.0, 0.0, -0.08])
result = fit_arm(arm, [fast, (; held..., arm = loaded)]; tie_armature = true, hold = true, solver = :semi_implicit)
```

**More**

| Function | What it does |
|---|---|
| `fit_friction` | adds a learned friction term to a fit |
| `design_signal` | finds the test move that tells the most about a joint |
| `drift` | lists what changed between two fits of the same joint |
| `explore_live` | the slider view as a native window, running the full model (`using GLMakie` first) |
| `solver = :stick_slip` | whole-arm steps as MuJoCo takes them: held commands, static friction that stops a joint dead. With the firmware ramp it is closer on step moves (8.0 against 9.0 mrad in MuJoCo) and further off with a payload (9.1 against 7.3) |
| `mujoco_xml`, `urdf_xml`, `save_servos` | export |

No log yet? `julia --project examples/quickstart.jl` makes one with known values and fits it.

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

The first 189 logs of the real SO-101 and the values fitted from them are also on the Hugging Face
Hub as a dataset: [karinakk/so101-actuator-logs](https://huggingface.co/datasets/karinakk/so101-actuator-logs).

| Tool | What it does | Tested on |
|---|---|---|
| `hardware/log_feetech.py` | records a test move of one Feetech STS servo (SO-100, SO-101), with the other joints held; steps, slow or random moves; optionally speed, load, voltage, temperature and current | a real SO-101, all six joints |
| `hardware/read_registers.py` | reads the servos' controller settings | a real SO-101 |
| `hardware/log_feetech_arm.py` | records all joints moving at once | a real SO-101 |
| `hardware/campaign.sh` | records the full set of moves on every joint | a real SO-101 |
| `hardware/calibrate_so101.jl`, `hardware/replay_mujoco.py` | fit the official MuJoCo model's actuators to whole-arm logs and replay the logs in MuJoCo | logs of a real SO-101 |
| `hardware/teleoperate.py` | records a follower copying a leader moved by hand | a real SO-101 leader and follower |
| `hardware/campaign_arm.sh`, `hardware/campaign_leader.sh` | whole-arm moves in three poses; the single-joint set for a leader arm | a real SO-101 |
| `hardware/calibrate_so101_loads.jl`, `hardware/drive_check.py`, `hardware/fit_leader_arm.jl` | the fit with payload logs, the check against the servos' drive signal, the leader as a whole arm | logs of a real SO-101 |
| `hardware/telemetry_summary.py` | top speed, load, current and voltage the servos reported | a real SO-101 |
| `hardware/log_dynamixel.py` | the same for Dynamixel X-series servos (Koch, WidowX) | not yet run on hardware |
| `hardware/lerobot_to_csv.py`, `hardware/fit_lerobot.jl` | convert episodes of a LeRobot dataset and fit them | `lerobot/svla_so101_pickplace` from the Hugging Face hub |

The loggers move a joint only with `--move`, by at most 0.15 rad either side of where
it started, and switch the motor off when they end. Try one first on a single servo
with nothing attached.

For a good fit: start at rest, log at 100 Hz or more, keep clear of the joint limits,
and make the steps large enough that the motor reaches its torque limit. Fit step logs
together with a minute of ordinary teleoperation: on the real SO-101 that set of values
is the best on hand-moved motion and costs 0.3 mrad on step moves, and it is the one
shipped in the Python package. If the arm will carry something, add a log or two with
the load; its mass need not be known (`fit_payload` estimates it). LeRobot datasets are
usually 30 frames per second, which is slow for motor gains.

## Limits

- **Not ahead everywhere.** BAM's published values beat ours on the follower's elbow
  (5.0 against 5.6 and 6.3 mrad), and on the leader our lead over `mujoco.sysid` is smaller
  (12.5 and 11.6 against 14.7 and 13.3). The leader's elbow motor heats up holding the arm,
  and at 57 °C its error roughly doubles.
- **Stiff position control hides the gains.** From a position log of a stiff servo only
  the time constant, the torque or acceleration limit, the delay and the deadband can be
  measured, not gain and damping separately. See [More arms](docs/RESULTS_SIM.md#more-arms).
- **One follower and one leader arm measured directly**, five more through public
  datasets at 20 to 30 frames per second with nominal angles. A real servo also has a voltage-dependent
  torque limit and temperature effects that are not in the model.
- **One gain and one force range per joint do not cover every load.** Values fitted on
  the empty arm are too stiff under a payload, values fitted with a payload are worse
  on step moves of the empty arm, and neither predicts the servo's own drive signal.
  An optional gain that falls with the gravity torque (`kp_load`) helps by about 1 mrad
  on 250 g and on empty step moves, but only when payload logs are in the fit, and it
  still does not match empty-arm values on the empty arm. MuJoCo's position actuator
  cannot hold it, so `actuatorid.sim.LoadDependentGain` has to set the gain every step
  ([results](hardware/results/so101_load_gain.md)).
- **The Isaac Lab export is not tried inside Isaac Lab here.** It is checked against the
  field names in the Isaac Lab 3.x sources (2.x names the effort limit differently);
  PhysX and MuJoCo also step differently. The mjlab export was built in mjlab 1.6.1 on
  the SO-101 model, whose compiled actuators then carry the fitted values; its delay
  runs in mjlab and was not checked there.
- **MJX ignores the actuator delay.** MuJoCo on the GPU (MJX 3.10) loads a model with
  `delay` and runs it as if there were none, without a warning. For MJX or MuJoCo
  Playground use `calibrated_model(xml, native_delay=False)` and delay the commands in
  the environment, as `DelayedCommands` does. MuJoCo Warp is not checked here.
- **The delay buffer has to be primed after a reset.** MuJoCo 3.5 and newer delay the
  command themselves, but fill the buffer with zeros, so for the length of the delay the
  arm is driven toward zero. `actuatorid.sim.prime` fills it with the current command;
  replayed on the real logs this matches the delay applied by hand to within 0.04 mrad,
  and without it the error is 0.3 mrad higher. MuJoCo rounds the delay up to whole
  timesteps.
- **Backlash, deadband, load-dependent friction and the motion profile are checked on
  synthetic logs only.** MuJoCo has none of them to compare with.
- **Error bars are the noise of one recording, not how the arm varies.** Fits of the same
  arm on other moves or with a payload land 2 to 9 standard errors away (to cover 95% of
  them takes ±9, not ±2), so randomization ranges come from several fits, not from one
  fit's error bars.
- **A multithreaded fit from Python can crash inside Julia** (seen on one dataset, twice).
  Set `PYTHON_JULIACALL_THREADS=1` if it does; the fit is slower but finishes.
- **The acceleration limit is measured on one SO-101.** On six public LeRobot datasets
  (teleoperated, 30 Hz) it never shows, so fit it (`fit_acceleration`, `--acceleration fit`)
  rather than assume it ([table](hardware/results/presets_acceleration.md)). A policy trained without the ramp fails with it: in MuJoCo the
  best one goes from 2.3 to 59 mrad. Train with it (`learned_policy.py lm ... VALUES^39.0`).
- **Whole-arm fits take link masses as known.** Where gravity is too weak to give the
  torque scale, the rotor inertia has to be given, as on the Koch arm.
- **Joint limits are not modelled.** Keep test moves away from them.
- **Coulomb friction needs a slow log.** From fast moves alone it is often 5% off or
  more; its whole effect on the SO-101 is about two encoder counts. Adding a log of
  slow moves brings it within 2% on the whole arm.
- **Error bars cover rounding, not a wrong model.** On thirty simulated joints with the
  encoder's rounding the truth lies within two standard errors in 89% of the values and
  within three in 98% (`validation/error_bars.jl`; 95% and 99.7% would be ideal).
  Against MuJoCo's SO-101 joints only 7 of 20 values are within three: there the
  single-joint model is itself an approximation, which no error bar shows.
- **The learned friction is only valid for speeds the log reached.**

## Related work

- [Rhoban BAM](https://github.com/Rhoban/bam) fits rich friction models for servos,
  including the STS3215, on a pendulum test rig with a gradient-free optimizer.
- [`mujoco.sysid`](https://github.com/google-deepmind/mujoco/tree/main/python/mujoco/sysid)
  fits MuJoCo model parameters with Gauss-Newton and finite-difference Jacobians.
  A head-to-head on the SO-101 is in [the simulated results](docs/RESULTS_SIM.md#head-to-head-with-mujocosysid), and one with BAM follows it.

ActuatorID.jl differs in four ways: exact derivatives through the solver, no simulator
or test rig needed to fit, a fitted command delay as part of the actuator, and a
learned friction term. Both give error bars that say when a value cannot be measured. It is validated on a real SO-101 follower and leader, with
over 500 recordings in the repository. The papers
behind each method are listed in [docs/REFERENCES.md](docs/REFERENCES.md).

## Development

```sh
git clone https://github.com/KarinaKKarinaK/ActuatorID.jl
cd ActuatorID.jl
julia --project -e 'using Pkg; Pkg.test()'
```

Over 1400 tests in about two minutes, with fixed random seeds, run on Linux and
macOS with the long-term-support and the current Julia release on every push.

| Path | What is in it |
|---|---|
| `src/` | joint model, optimizer, fits, learned friction, arm dynamics, export, reports |
| `ext/` | the native explorer, loaded with Makie |
| `test/` | unit tests, parameter recovery, checks against MuJoCo |
| `validation/` | MuJoCo scripts, their logs with true values, and the results quoted above |
| `benchmark/` | the same fit in Julia, JAX and SciPy; the BAM and `mujoco.sysid` comparisons |
| `docs/make_figures.py` | the README chart and animation |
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
