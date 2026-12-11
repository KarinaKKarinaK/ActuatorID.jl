<div align="center">

# ActuatorID.jl

**Differentiable system identification for robot arm actuators.**

Give it a few seconds of logged motion. It returns the gains, torque limit, friction,
delay, backlash and rotor inertia of every joint, with error bars, ready for MuJoCo or URDF.

[![CI](https://github.com/KarinaKKarinaK/ActuatorID.jl/actions/workflows/ci.yml/badge.svg)](https://github.com/KarinaKKarinaK/ActuatorID.jl/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![Julia 1.10+](https://img.shields.io/badge/julia-1.10%2B-9558b2.svg)](https://julialang.org)

[Install](#install) · [Usage](#usage) · [Real arm](#results-on-a-real-arm) · [Simulation](#results-in-simulation) · [The model](#the-model) · [Real arms](#real-arms) · [References](docs/REFERENCES.md)

</div>

| | |
|---|---|
| **47 to 7 mrad** | error of the official SO-101 MuJoCo model against a real arm, before and after calibration, on moves kept out of the fit |
| **51 to 8 mrad** | the same calibration a day later, on 42 logs in three poses that no fit ever saw; `mujoco.sysid` fitted to the same data: 13 mrad, or 9 when it is given the delays fitted here |
| **3 to 6 mrad** | error on moves of a real SO-101 that the fit never saw, on five of six joints; 110 to 215 mrad without an actuator model |
| **Within 1.1%** | in simulation: gain, damping, torque limit and rotor inertia of all six SO-101 joints, in physical units, and Coulomb friction within 2%, from two short logs |
| **0.5 to 0.8 mrad** | how closely MuJoCo replays the log with the fitted values put back in |
| **15 s** | whole-arm fit of one log, against 45 s for `mujoco.sysid` from the same start on the same log |
| **34 ms** | to fit one joint: faster than the same fit in JAX (51 ms) and 500 times faster than SciPy (18 s) |
| **3.6 to 1.0 mrad** | error on a joint with sticky friction, once a small neural network learns what the physics misses |

> **Status.** Tested on a real SO-101 on 2026-12-10 and 2026-12-11, all six joints, 189 logs in the
> repository. The fitted model predicts moves it never saw to 3 to 6 mrad on five of
> six joints, where a simulator without an actuator model is off by 110 to 215 mrad.
> The other numbers on this page come from robot models running in MuJoCo and are
> marked as simulated.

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

Python, through a thin wrapper that installs Julia on first use ([python/](python)):

```sh
pip install actuatorid
```

```python
import actuatorid
log = actuatorid.load_log("wrist_roll.csv")            # columns t, command, angle
result = actuatorid.fit(log, stiff=True)               # a Feetech or Dynamixel servo
predicted = actuatorid.simulate(result, log["t"], log["command"], angle0=log["angle"][0])
arm = actuatorid.fit_arm("arm.toml", [arm_log], start)  # whole arm; arm["mujoco_xml"] goes into the model
```

Julia:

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
| `mujoco_xml`, `urdf_xml`, `save_servos` | export |

No log yet? `julia --project examples/quickstart.jl` makes one with known values and fits it.

## Results on a real arm

A real SO-101 follower (Feetech STS3215 servos at 7.4 V), logged at 170 Hz. 189 logs are
in the repository: every joint moved in turn with the others held (`hardware/logs`), the
same again with the servo's own speed, load and current (`hardware/logs_telemetry`),
and the whole arm moving at once (`hardware/logs_arm` and `hardware/logs_arm2` hold the 42 of the second day,
with telemetry). Every model is fitted on some logs and scored on
logs it never saw. `hardware/fit_so101.jl` reproduces all of it; the full output is in
[hardware/results/so101.md](hardware/results/so101.md). One encoder count is 1.53 mrad.

**Sim to real, measured in MuJoCo.** The real arm's commands are replayed in MuJoCo with
the official SO-101 model, first as distributed, then with the actuator values fitted
here (`hardware/calibrate_so101.jl`, fitted on two whole-arm logs). Error against the
real arm on two whole-arm moves kept out of the fit, mrad RMS:

| Joint | Official model | Calibrated |
|---|---|---|
| shoulder_pan | 46 to 47 | 5.0 to 5.3 |
| shoulder_lift | 43 to 45 | 8.6 to 9.1 |
| elbow_flex | 44 to 46 | 10.8 to 11.3 |
| wrist_flex | 48 | 6.9 to 7.3 |
| wrist_roll | 48 | 4.4 to 4.6 |
| gripper | 49 to 50 | 3.8 to 4.0 |
| all joints | 47 | 7.1 to 7.3 |

**Head-to-head on real data.** `mujoco.sysid` fitted to the same two real logs from the
same starting values (`hardware/sysid_so101.py`), both scored by the same replay on
the two moves kept out:

| | ActuatorID.jl | `mujoco.sysid` |
|---|---|---|
| Error on the unseen moves, all joints | 7.1 to 7.3 mrad | 11.0 to 11.3 mrad |
| Worst joint | 11.3 mrad (elbow) | 19.0 mrad (shoulder lift) |
| Fit time | 26 s | 70 s |

Most of the difference is the command delay, which ActuatorID.jl fits and MuJoCo's
model does not have (see the next table). BAM could not be run on these logs: it fits logs from its own
pendulum test rig.

The calibrated values are in [hardware/results/so101_calibrated.xml](hardware/results/so101_calibrated.xml),
ready to paste into the model, and as a table with error bars in
[so101_calibration.md](hardware/results/so101_calibration.md). The official model
moves much faster than the real servo: it has a position gain of 998 N m/rad where
the arm behaves like 40 to 90, and no delay where the arm has 11 to 34 ms. MuJoCo has
no actuator delay, so the replay delays each command itself
(`hardware/replay_mujoco.py`); a policy trained in simulation needs the same.
`sh hardware/sim_to_real.sh so101_new_calib.xml` reproduces the table. The values are
from one arm at 7.4 V with the pose range of these logs; another arm, supply or
firmware setting will differ, which is what the tool is for.

**The next day, new poses.** The same values, with nothing refitted, replayed on 42
whole-arm logs recorded a day later: three poses, two of them new, and moves of random
steps as well as the steps above ([results](hardware/results/so101_second_day.md),
`sh hardware/second_day.sh so101_new_calib.xml`). Mean error over the 42 logs, mrad RMS:

| Joint | Official model | ActuatorID.jl | `mujoco.sysid` | `mujoco.sysid`, given our delays |
|---|---|---|---|---|
| shoulder_pan | 52.4 | 5.9 | 7.7 | 6.6 |
| shoulder_lift | 45.7 | 10.0 | 19.6 | 12.3 |
| elbow_flex | 49.9 | 12.9 | 18.8 | 13.2 |
| wrist_flex | 52.5 | 8.0 | 10.3 | 8.2 |
| wrist_roll | 52.7 | 4.5 | 6.7 | 5.6 |
| gripper | 49.6 | 4.1 | 8.6 | 4.1 |
| all joints | 50.7 | 8.2 | 13.1 | 9.1 |

Most of the difference to `mujoco.sysid` is the command delay, which it cannot fit:
when it is handed the delays fitted here and fits the rest (last column,
`hardware/sysid_so101.py` with a third argument), it comes to 9.1 mrad against 8.2.
Without a delay the values fitted here would be worse than its own (17.0 mrad).

**Natural motion.** A leader arm moved by hand, the follower copying it
(`hardware/teleoperate.py`): five runs of 60 s that are in no fit, the kind of motion a
LeRobot recording holds ([results](hardware/results/so101_natural_motion.md),
`sh hardware/natural_motion.sh so101_new_calib.xml`). "Mixed" fits use two step logs
and a sixth such run. Mean error, all joints, mrad RMS:

| Values from | Natural motion, 5 runs | Step moves, 38 unseen logs |
|---|---|---|
| Official model | 40.5 | 50.9 |
| ActuatorID.jl, step logs | 7.4 | 8.3 |
| ActuatorID.jl, mixed | 6.2 | 8.6 |
| `mujoco.sysid`, step logs | 9.4 | 13.2 |
| `mujoco.sysid`, step logs, given our delays | 7.2 | 9.1 |
| `mujoco.sysid`, mixed | 8.0 | 12.9 |
| `mujoco.sysid`, mixed, given our delays | 10.2 | 11.6 |

A minute of ordinary teleoperation in the fit improves natural motion by a sixth and
costs little on step moves. With a 66 to 70 g object in the gripper and no change to
the simulation, the joints that carry it are 40 to 80% further off (elbow 8 to 11 mrad
without, 13 to 18 with; `hardware/logs_payload`).

**With something in the gripper.** Fitted on the empty arm, the values are too stiff:
with about 250 g in the gripper the real joints sag far more than they predict. A
single load lets the position gain trade against other values; logs with and without a
known payload do not. `hardware/calibrate_so101_loads.jl` adds two logs with the 250 g
payload to the fit (`with_payload`) and scores both sets of values on logs in no fit
([results](hardware/results/so101_loads.md), from the simulator of this package), mrad RMS
over the five joints that move:

| Test | Fitted on the empty arm | Fitted with payload logs |
|---|---|---|
| 250 g in the gripper, 3 logs | 15.7 | 9.3 |
| 66 to 70 g in the gripper, 2 logs | 8.5 | 7.4 |
| Empty, teleoperation, 5 runs | 7.4 | 6.5 |
| Empty, step moves, 40 logs | 8.9 | 10.4 |

In MuJoCo, with the payload placed in the jaws (`hardware/replay_mujoco.py --payload`),
the same logs give 8.6 mrad at 250 g and 7.4 at 66 to 70 g, against 15.5 and 8.4 for
the values fitted on the empty arm and 13.9 and 8.8 for those of `mujoco.sysid` given
our delays. The payload does not have to be weighed: `fit_payload` tries a range of
masses and found 302 g for the object its owner put at about 250 g, with an error
curve that is flat from 280 to 400 g.

The gains of the three loaded joints drop to between a half and three quarters (elbow
42 to 30 N m/rad). The values are better wherever the load or the motion differs from
the test moves and worse on step moves of the empty arm: one gain and one force range
per joint cannot do both, which is the limit of this model form. The payload's weight
is the owner's estimate and its place in the jaws is assumed.

**The motor's own drive signal.** The servos report how hard they drive. At rest that
follows the position error at 3.4 to 6.1 per radian on every joint, while the values
fitted from positions, here or by `mujoco.sysid`, imply 14 to 229 per radian
([table](hardware/results/so101_drive_check.md), `hardware/drive_check.py`). Forcing
the measured ratio into the fit doubles the error on step moves, so it is not used. No
set of values reproduces both the motion and the drive: the fitted gain and force range
describe how the joint moves, not what its controller computes. Lighter links do not
explain it either: with all link masses scaled to 40, 60 or 80% the fit leaves the
same errors.

**A second arm.** The leader of the same kit, with faster, lighter-geared servos, fitted
as a whole arm on three logs and scored on four others ([results](hardware/results/leader_arm.md),
`hardware/fit_leader_arm.jl`): 10.2 mrad over all joints, against 52.5 without a model
and 36.5 with the follower's values. Shoulder lift and elbow are at 14 to 17 mrad. Its
links are taken to be the follower's, which is not exact.

The elbow stays the weakest joint. The servo's own telemetry shows why this model form
has a floor there: at rest the motor drive follows the position error at 3.4 to 6.2 per
radian on every joint, a much softer law than the gain the motion needs, so the real
servo does something between the two that one gain and one delay cannot express.

**From a LeRobot dataset in one command.** `pip install "actuatorid[lerobot]"`, then

```
actuatorid-lerobot file-000.parquet --units normalized --range-deg 200 --out so101_actuators
```

fits all episodes of the file but the last as a whole arm, predicts the last, and
writes the MuJoCo lines. On five episodes of `lerobot/svla_so101_pickplace` (someone
else's arm, 30 frames per second) it takes four and a half minutes on a laptop and
predicts the episode kept out to 3.9, 8.0, 17.0, 6.2 and 3.2 mrad on the five arm
joints, where a simulator without an actuator model is 42 to 138 mrad off (angles
nominal: the dataset does not give the joint ranges). The gripper closes on objects
there, which no actuator model predicts (76 against 148).

**Someone else's arm, from a public LeRobot dataset.** Six teleoperated episodes of
`lerobot/svla_so101_pickplace`, fitted on four and scored on two
([results](hardware/results/lerobot_dataset.md)). The time constants come out at 42 to
60 ms, the same range as on the arm above, and the fit removes 87 to 97% of the
tracking error on five joints (the gripper closes on objects, which no actuator model
predicts). The dataset is at 30 frames per second and stores a share of each joint's
range, so the angles are only nominal; lag and delay do not depend on that.

**Moves the fit never saw, one joint at a time.** Fitted on three logs per joint, scored on a repeat and on
two moves of random steps of up to 29 degrees. "No model" is a simulator that assumes
the joint is where it was told to be, mrad RMS:

| Joint | No model | Six motor values | `stiff = true` |
|---|---|---|---|
| shoulder_pan | 213 | 11.1 | 4.2 |
| shoulder_lift | 111 | 9.4 | 5.7 |
| elbow_flex | 162 | 10.5 | 10.7 |
| wrist_flex | 165 | 8.2 | 5.1 |
| wrist_roll | 215 | 11.7 | 4.8 |
| gripper | 167 | 7.0 | 3.3 |

On small moves (steps of up to 9 degrees) shoulder pan, wrist roll and gripper are
predicted to 1.3 to 1.8 mrad, about one encoder count; the three joints that carry a
gravity load to 3.5 to 7.6 mrad.

**The whole arm moving at once**, each joint predicted by the model fitted on its
single-joint logs: 4 to 18 mrad, against 28 to 96 mrad with no model. Shoulder lift and
elbow are the worst, as the load on them changes with the pose of the other joints,
which a single-joint model does not see.

**Six servos of one type give the same numbers**, fitted independently:

| | Fitted from positions | The servo's own reading |
|---|---|---|
| Acceleration | 41.9 to 43.3 rad/s² on all six joints | speed rises by 42 to 45 rad/s² on the unloaded joints |
| Top speed | 4.6 to 4.7 rad/s where the moves reached it | 4.4 rad/s |
| Time constant | 57 to 61 ms on the four joints with little load | |
| The same move recorded three times | 54.1, 51.5 and 51.2 ms, error bars 0.6 to 1.0 ms | |

What the real servo taught us:

- **Its controller is stiff.** A joint follows a new target with a fixed acceleration and
  top speed and then like a first order lag. From a position log, gain and damping
  cannot be told apart, so `stiff = true` fits what the log does hold.
- **The textbook motor model is 2 to 3 times worse on this servo** (the "six motor
  values" column), and a simulator without an actuator model 20 to 50 times worse.
- **Loaded joints are the open problem.** Elbow and shoulder lift are predicted to 9 to
  11 mrad. Two explanations were tested and ruled out. Supply voltage: it drops only
  0.3 V per amp and the drive is at full power in under 2% of the samples
  ([telemetry](hardware/results/so101_telemetry.md)), so the motors are not short of
  torque. Extra weight at the wrist: adding up to 300 g to the model changes nothing,
  because in one pose weight and gain cannot be told apart. Logs in several poses are next.
- **The servo's own settings** are in [hardware/results/so101_registers.md](hardware/results/so101_registers.md):
  P 16 or 32, D 32, I 0, no acceleration profile set, although the response shows one.

## Results in simulation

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
dynamics and a smoothed friction model.

### Head-to-head with BAM

[BAM](https://github.com/Rhoban/bam) fits logs from a pendulum test rig, so the rig was
built in MuJoCo: one joint with the SO-101's motor values swinging 0.5 kg on a 0.2 m
arm, logged at 200 Hz with the 4096 count encoder. Both tools fit the same three logs
(BAM's own trajectories) and then predict two logs neither has seen
(`benchmark/bam_logs.py`, `benchmark/bam_compare.jl`, BAM commit `a3d02da`).

| | Fit time | Prediction error, `half_sine` | Prediction error, `sin_sin` |
|---|---|---|---|
| ActuatorID.jl | 8 s | 0.65 mrad RMS | 0.71 mrad RMS |
| BAM, model m1, 3000 trials | 69 s | 0.47 mrad RMS | 0.50 mrad RMS |
| BAM, model m6, 3000 trials | 135 s | 40.6 mrad RMS | 89.0 mrad RMS |
| BAM, model m6, 20000 trials | 818 s | 0.51 mrad RMS | 0.51 mrad RMS |

BAM's simplest model predicts better, by 0.2 mrad, and sits almost on the 0.44 mrad
floor that the encoder's rounding sets. ActuatorID.jl is 8 to 100 times faster and
needs no trial budget to be chosen. Two things favour BAM here: it is told the mass
and length of the pendulum, while ActuatorID.jl fits gravity from the data, and the
trajectories and log rate are its own. One favours ActuatorID.jl: the truth is a
MuJoCo position actuator, close to its own model.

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

With the semi-implicit integrator a whole-arm fit of any of them takes 30 to 90
seconds. What the fits recover differs:

- **SO-100**, with a slow log added: position gain within 3.3%, velocity gain within
  0.6%, Coulomb friction within 7.1%, torque limit within 5.2%, rotor inertia within 4.9%.
- **Franka Panda and FR3, UR5e, iiwa 14, Lite6, xArm7:** the time constant with which a
  joint follows its command, (kv + damping) / kp, comes out within 1.4 to 5.0%. Gain
  and damping on their own are not recovered, and the fit mostly says so by reporting
  them as not determined. This is a property of stiff position control, not of these
  arms: the joint follows its target like a first order lag, and a position log then
  holds the ratio but not the two values. The real SO-101 servo behaves the same way.
- **Not solved:** the Kinova Gen3 (time constant 20% off), one joint of the xArm7 that
  is replayed 19 mrad off, and the Unitree Z1, where even the true values do not
  replay the log in this model. The Z1 has strong joint friction on very light links;
  a finer step does not help, so the cause is in the friction model, not the solver.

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
and make the steps large enough that the motor reaches its torque limit. LeRobot
datasets are usually 30 frames per second, which is slow for motor gains.

## Limits

- **Stiff position control hides the gains.** From a position log of a stiff servo only
  the time constant, the torque or acceleration limit, the delay and the deadband can be
  measured, not gain and damping separately. See [More arms](#more-arms).
- **One follower and one leader arm so far.** A real servo also has a voltage-dependent
  torque limit and temperature effects that are not in the model.
- **One gain and one force range per joint do not cover every load.** Values fitted on
  the empty arm are too stiff under a payload, values fitted with a payload are worse
  on step moves of the empty arm, and neither predicts the servo's own drive signal.
- **The delay has to be applied by the user.** MuJoCo has no actuator delay; in Python
  `actuatorid.DelayedCommands` holds each command back by the fitted delay.
- **Backlash, deadband, load-dependent friction and the motion profile are checked on
  synthetic logs only.** MuJoCo has none of them to compare with.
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
  A head-to-head on the SO-101 is in [Results](#head-to-head-with-mujocosysid), and one with BAM follows it.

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
