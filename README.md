<div align="center">

# ActuatorID.jl

**Make your simulated robot arm move like the real one.**

Give it logged motion of your arm, from a LeRobot dataset or a minute of test moves.
It returns the gains, torque limit, friction, delay and rotor inertia of every joint,
with error bars, ready for MuJoCo or URDF. Measured values for the SO-101 are included.
No install needed to try it: [fit an SO-100 or SO-101 dataset in the browser](https://huggingface.co/spaces/karinakk/actuatorid).

[![CI](https://github.com/KarinaKKarinaK/ActuatorID.jl/actions/workflows/ci.yml/badge.svg)](https://github.com/KarinaKKarinaK/ActuatorID.jl/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
[![Julia 1.10+](https://img.shields.io/badge/julia-1.10%2B-9558b2.svg)](https://julialang.org)
[![PyPI](https://img.shields.io/pypi/v/actuatorid.svg)](https://pypi.org/project/actuatorid/)
[![Try it on Hugging Face](https://img.shields.io/badge/%F0%9F%A4%97%20Space-try%20it%20online-yellow.svg)](https://huggingface.co/spaces/karinakk/actuatorid)
[![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/KarinaKKarinaK/ActuatorID.jl/blob/main/notebooks/quickstart.ipynb)

[Statement of need](#statement-of-need) · [Quick start](#quick-start) · [Install](#install) · [Usage](#usage) · [Results](#results) · [Limits](#limits) · [Related work](#related-work) · [Getting help](#getting-help) · [Development](#development) · [API docs](https://karinakkarinak.github.io/ActuatorID.jl/dev/) · [References](docs/REFERENCES.md)

</div>

<p align="center"><img src="docs/so101_three_arms.gif" width="860" alt="Animated MuJoCo replay of one run of a real SO-101: the real arm, the stock MuJoCo model and the calibrated model move side by side. The stock model's gripper is off by up to 51 mm, the calibrated one by 8 mm."></p>

<p align="center">One real run, kept out of every fit, replayed in MuJoCo. Left to right: the real arm, the stock model (gold) and the calibrated model (green), each with the real arm as a faint ghost. Made with <code>docs/make_video.py</code>.</p>

<p align="center"><img src="docs/real_arm_results.png" width="860" alt="Bar charts of error on the real arm in mrad, lower is better. Follower against mujoco.sysid: 6.4 and 6.3 for mujoco.sysid, 4.3 and 4.3 for ActuatorID.jl. Follower against BAM: 4.9 and 5.4 for BAM, 4.3 and 4.0 for ActuatorID.jl. Leader against mujoco.sysid: 14.7 and 13.3 for mujoco.sysid, 12.5 and 11.6 for ActuatorID.jl. A policy trained in simulation and run on the real follower: stock model 25.7, mujoco.sysid 9.1, ActuatorID.jl 6.4."></p>

Commands designed in MuJoCo with each tool's values, played on the real arm in turns, three rounds per path.
Ours (green) is what `actuatorid calibrate --record` wrote, unchanged.
[Every round](hardware/results/head_to_head.md), [policy runs](hardware/results/so101_learned_policy_both_tools.md).

## Key numbers

| | |
|---|---|
| **51 to 8 mrad** | error of the official, uncalibrated SO-101 MuJoCo model against a real arm, before and after calibration (50.7 to 8.2), on 42 logs in three poses recorded a day after the fit (`hardware/second_day.sh`) |
| **16.9 to 3.8 mrad** | tracking error of a real SO-101 following a path, commands designed in the stock model and in the calibrated one |
| **4.3 against 6.3 to 6.4** | the same test from one `--record` command, against `mujoco.sysid` fitted on the same logs without the firmware ramp; on a second arm 11.6 to 12.5 against 13.3 to 14.7. Ahead in all twelve rounds. The lead is the ramp model: handed the same ramp, `mujoco.sysid` comes within 0.1 mrad, and left to find it, it does so only from a start near the answer ([results](benchmark/results/sysid_ramp.md)) |
| **6.8 against 9.1 to 9.6** | a policy trained in simulation on ActuatorID values against ones trained on `mujoco.sysid` values (fitted without the ramp), run blind on the real follower: 18 paths, letters shuffled every block, scored before unblinding. Lowest error in all six blocks ([session 2026-12-15](hardware/results/so101_session_2026-12-15.md)). As above, this measures the ramp model, not the fitting method |
| **2.2 mrad floor** | how much one arm differs from itself when the same command runs five times; the follower fit is at 4.2 to 4.6 on fresh logs (`hardware/session_2026_12_15.py`) |
| **56 to 23 mrad on 60 public arms** | median held-out error of the stock SO-101 MuJoCo model against each arm's own fit, on other people's LeRobot datasets, 36 of them recorded with LeRobot before 0.2 and mapped to the model's zeros (29 with `library:sts3215-community`, leave-one-out for the arms it is made from); the fit beats stock on 56 of 60 arms, the community entry on 59 of 60 (`benchmark/public_arms.py`, [results](benchmark/results/public_arms.md)) |
| **48 to 25 mrad on 39 public Koch arms** | the same test on Dynamixel arms: median held-out error of MuJoCo Menagerie's Koch model (`low_cost_robot_arm`, joint limits off) against each arm's own fit, arm joints, LeRobot datasets recorded before 0.2; the fit beats stock on 38 of 39, and the median of the other arms' fits (29 mrad) beats stock on 39 of 39 (`benchmark/public_arms_dynamixel.py`, [results](benchmark/results/public_arms_dynamixel.md)) |
| **Two real arms** | follower and leader, different gearboxes: 3 to 9 times less simulation error than the stock model on both |
| **Within 1.1%** | in simulation, where the truth is known: gain, damping, torque limit and rotor inertia of all six SO-101 joints, from two short logs |
| **13 times faster than BAM** | on BAM's pendulum benchmark, simulated: 4.5 s against 58 s on one core, with the same accuracy, at the 0.44 mrad the encoder's rounding leaves |

Tested on a real SO-101 follower and leader from 2026-12-10 to 2026-12-15, over 900 recordings
in the repository, every result on logs the fit never saw.

## Statement of need

ActuatorID is for people who train robot policies in simulation and run them on hobby servo
arms such as the SO-100, SO-101 and Koch. The simulated actuators of these arms do not match
the real ones: the official SO-101 MuJoCo model is 51 mrad off a real arm, and a policy trained
on it carries that error to the robot. The values that close the gap (gain, torque limit,
friction, delay and rotor inertia of each servo) are not on a datasheet and have to be measured.
BAM fits servos on a pendulum test rig; `mujoco.sysid` fits MuJoCo parameters with a simulator
in the loop. ActuatorID fits all joints of the assembled arm together from logged motion,
such as a LeRobot dataset or a minute of test moves, with exact derivatives
through its own solver, a fitted command delay and firmware acceleration ramp, and error bars
on every value. It writes the result for MuJoCo, URDF, Isaac Lab, mjlab and Genesis.

## Quick start

Calibrate your own SO-100 or SO-101. Every arm needs its own fit.

```sh
pip install "actuatorid[arm]"
actuatorid setup                                  # once: installs Julia and compiles, about 3 minutes
actuatorid calibrate --record /dev/ttyACM0 --model so101
```

No arm at hand? Fit someone else's from the Hugging Face Hub (`pip install "actuatorid[lerobot]"`):

```sh
actuatorid calibrate --hf-dataset user/repo --model so101
```

The arm moves around three poses for about three minutes, then the tool fits, scores a log
it kept out, and writes a calibrated MuJoCo model plus Isaac Lab, mjlab and Genesis files. It also writes
`my_arm_ranges.toml`, each value -/+ 2 standard errors widened to the spread between logs fitted alone, for domain randomization. Already calibrated the
arm in LeRobot? Add `--lerobot-id my_arm` to record with its ids and limits. Keep a hand
on the power switch the first time. Record the default routine, about two minutes of motion; the fit then takes
about 75 s (3 cores of a Mac mini M4, [data](benchmark/results/data_needed.md)). Without `actuatorid setup` the first fit does the same setup itself.
`--record` without a port lists the serial ports found. Units of LeRobot data are read from the data
(`--units` overrides), and `--out` defaults to `my_arm` or the dataset's name.
`--model so101` downloads the official model once, with its meshes, from the
[SO-ARM100 repository](https://github.com/TheRobotStudio/SO-ARM100) (`Simulation/SO101`, Apache-2.0);
a path to your own model file works too. `actuatorid --help` lists every command; the older
`actuatorid-calibrate` style names still work. `--verbose` shows Julia's raw setup output
(otherwise in `~/.cache/actuatorid/julia-setup.log`).
Details: [calibration guide](docs/CALIBRATE.md).

No arm at hand? Fit a public LeRobot dataset and score it against the stock model:

```sh
pip install "actuatorid[lerobot,mujoco]"
actuatorid calibrate --hf-dataset user/so101_dataset --units degrees --compare so101_new_calib.xml --out their_arm
```

A Hub dataset recorded at 90 fps or less is teleoperation, which leaves some values flat, so the fit starts at `library:sts3215-community` with a weak prior toward it, its weight picked on the last fitted episode (about 50 s more). On 60 public arms the median held-out error is 21.6 mrad against 23.2 for a plain fit and 29.1 for the community values ([data](benchmark/results/teleop_prior.md)). A Koch dataset (`--servos dynamixel`) starts at `library:koch-community` the same way: on 40 public Koch arms, 37.3 mrad against 40.2 plain and 42.2 for the community values, better than plain on 23 of 40 ([data](benchmark/results/koch_prior.md)). `--start` turns it off, `--record` and log files are unchanged.

One page per arm, to keep or share: `actuatorid passport` records (or reads logs, or a Hub dataset), fits and
writes `my_arm_passport.html` with the fitted stiffness, friction, delay and acceleration limit per joint, the error
against the stock model and `library:sts3215-community`, and how each joint compares with 60 public arms. Weeks
later, `actuatorid drift` says what changed, with an exit code for scripts:

```sh
actuatorid passport --port /dev/ttyACM0 --model so101_new_calib.xml --out my_arm   # about a minute at one pose
actuatorid drift my_arm_passport.toml today_passport.toml                          # exits 1 if a value drifted
```

Or in the browser, nothing to install: [![Open In Colab](https://colab.research.google.com/assets/colab-badge.svg)](https://colab.research.google.com/github/KarinaKKarinaK/ActuatorID.jl/blob/main/notebooks/quickstart.ipynb)

## Install

Python ([python/](python)). Using fitted values needs only Python; fitting runs in
Julia, which the package installs on the first fit (about one to two minutes once, then a
few seconds to start):

```sh
pip install actuatorid               # fitting; add [arm], [mujoco] or [lerobot] for those parts
```

Julia, 1.10 or newer:

```julia
using Pkg
Pkg.add("ActuatorID")       # from the General registry; until it is listed there:
Pkg.add(url = "https://github.com/KarinaKKarinaK/ActuatorID.jl")
```

## Usage

| Command | What it does | Needs |
|---|---|---|
| `actuatorid setup` | installs Julia, compiles and loads the Python packages once, so the first fit starts as fast as later ones ([timings](benchmark/results/first_run.md)) | nothing |
| `actuatorid calibrate` | records or reads logs, fits every joint, writes MuJoCo, Isaac Lab, mjlab and Genesis files | an arm, logs or a Hub dataset |
| `actuatorid check` | checks a dataset before fitting: range gaps, joints at a limit, offsets, odd lags, too little motion | a dataset, no Julia |
| `actuatorid passport` | one-page report of an arm, compared with the stock model and 60 public arms | an arm, logs or a Hub dataset |
| `actuatorid drift` | what changed between two fits, exit code 1 on drift | two passports or values files |
| `actuatorid compare` | lines up a real log with a simulated one: error, lag, zero offset, sign and gain per joint | two logs, or a log and a model, no Julia |
| `actuatorid compensate` | commands that make the fitted arm follow a path (simulated tracking error, with and without) | a path CSV and a values file |
| `actuatorid export` | writes fitted values for Isaac Lab, mjlab or Genesis | a values file, no Julia |
| `actuatorid lerobot` | fits a LeRobot parquet file | a parquet file |
| `actuatorid policy` | runs a pretrained SO-101 reach policy in MuJoCo, or on the arm (dry run unless `--go`) | MuJoCo; an arm for `run --go` |

**No arm to record?** Use values measured on a real SO-101, in plain Python:

```python
import mujoco
from actuatorid.sim import calibrated_model, prime

model, _ = calibrated_model("so101_new_calib.xml")   # real-arm actuator values and delays
data = mujoco.MjData(model)
data.ctrl[:] = first_command
prime(model, data)                                   # after every reset
```

The values also come per servo model as `library:sts3215-follower` and `library:sts3215-leader`, wherever a
values file is taken (`-noramp` versions for simulators with no acceleration limit, see Limits), and on the Hugging Face Hub as
[karinakk/actuatorid-values](https://huggingface.co/datasets/karinakk/actuatorid-values).
`library:koch-community` is the median of 40 public Koch v1.1 datasets (Koch joint names, `--arm koch`): 42.2 mrad held out against 56.7 for the stock Menagerie model ([data](benchmark/results/koch-community.md)).

**Check a dataset before fitting:** `actuatorid check --hf-dataset user/repo` flags range gaps, joints at a limit, offsets, odd lags and joints that moved too little to fit (under 20 s or 10 deg), no Julia needed.

**Have a LeRobot dataset?** `actuatorid lerobot file-000.parquet --units normalized --range-deg 200 --out my_arm --model so101_new_calib.xml`
([try it in Colab](https://colab.research.google.com/github/KarinaKKarinaK/ActuatorID.jl/blob/main/notebooks/quickstart.ipynb)).

**Training in Isaac Lab, mjlab or Genesis?** `actuatorid export isaaclab my_arm.toml --dt 0.005 --acceleration 40 > my_arm_actuators.py`
(or `mjlab`, `genesis`). Genesis has no actuator delay, so its file carries a small command filter for the delay and
the firmware ramp.

**Changing a Feetech servo's registers?** `actuatorid calibrate logs/*.csv --actuator firmware --out my_arm` fits an
opt-in model of the STS3215's own position loop, with P, D, dead zone and torque limit taken from the register values
(stock STS3215 defaults, or `--registers FILE`) and only the motor fitted. It was closer on the locked test logs of all four sessions (0.6 to 0.8 mrad on the follower, 0.75 on the leader, 0.24 on the older follower), and after halving P
with no refit it predicted the arm at 6.7 to 7.0 mrad against 20.6 for the default model (one run per setting). It has no MuJoCo or Isaac Lab
actuator form, so nothing is exported ([results](benchmark/results/firmware.md)); to train or run policies on it in MuJoCo,
`actuatorid.sim.firmware_controller(model, "my_arm.toml")` runs the loop in your step loop, or sim2servo's `--firmware`.

### Commands that make the arm follow a path

`actuatorid compensate path.csv --values my_arm.toml --out commands.csv` writes the commands that make the fitted
arm follow a path, correcting for its delay, friction, firmware ramp and torque limit, by differentiating through
the fitted model. It prints the simulated tracking error per joint with the path sent as is and with the commands.
In simulation it cuts the error from 68.0 to 18.6 mrad over nine paths (18.9 when played in another day's fit) and
ties with the iterative learning control behind the 16.9 to 3.8 mrad result above
([benchmark](benchmark/results/compensate.md)). It has not yet been played on a real arm, where the gain will be smaller.

### For any sim-to-real project

Whatever you train, and on any arm with a MuJoCo model (no Julia for the last three):

- Fit an arm other than the SO-101 from its MJCF: `actuatorid calibrate a.csv b.csv --arm my_arm.xml --out my_arm`
- Find a joint zero, sign or delay mismatch between your arm and your sim: `actuatorid compare real.csv --model my_arm.xml`
- Fitted servos in your own MuJoCo loop, delay and ramp included: `servos = actuatorid.Servos(model, "my_arm.toml"); servos(data, action)`
- A domain randomization draw at each reset: `servos.reset(data, values=ranges.sample(ranges.load("my_arm_ranges.toml"), rng))`

**A policy to start from?** `actuatorid policy sim --target high` runs a small pretrained reach policy for the SO-101
(numpy MLP, 10 KB) in MuJoCo; `actuatorid policy run /dev/ttyACM0 --target high` prints what it would send, and moves
the arm with `--go`, through the recorder's limits and safety stops. It was trained on the follower's fitted values with
the firmware ramp and randomization. In simulation it ends within 10 mrad of held-out targets on 88% of reaches, against
5% for the same reach with no policy or with a policy trained on the stock model (the stock model already follows the path, so that training found nothing to correct), which leaves about 15 mrad of sag on the
fitted arm ([results](benchmark/results/reach_policy.md)). It has not been run on a real arm yet.

Presets for six more arms, domain randomization ranges, drift checks and the Julia API are
in [docs/USAGE.md](docs/USAGE.md).

## Results

- [Real arm](docs/RESULTS_REAL.md): every table, with the script that reproduces it.
- [Simulation](docs/RESULTS_SIM.md): known true values, and head-to-heads with `mujoco.sysid`, BAM, JAX and SciPy.
- [The model](docs/MODEL.md): the equations and how the fit works.
- [Real arms](docs/HARDWARE.md): loggers, recording scripts and tips for a good fit.
- Logs and fitted values on the Hugging Face Hub: [karinakk/so101-actuator-logs](https://huggingface.co/datasets/karinakk/so101-actuator-logs).

## Limits

- Two real arms measured directly, one SO-101 follower and one leader. Others only through public datasets (60 in `benchmark/results/public_arms.md`).
- Not better on every arm. On 60 public arms the arm's own fit beat the stock model on 56 and the community entry on 40; on teleoperated data with grasping, scored on one episode, a fit can lose (`benchmark/results/public_arms.md`).
- Not ahead everywhere: BAM's published values beat ours on the follower's elbow (5.0 against 5.6 and 6.3 mrad).
- On the leader our lead over `mujoco.sysid` without the ramp is smaller (12.5 and 11.6 against 14.7 and 13.3).
- Most of the model's lead over `mujoco.sysid` is the servo firmware's acceleration ramp, not the fitting method. Without the ramp for `mujoco.sysid` ours is at 9.0 and 4.6 mrad against its 10.2 and 7.3 (`hardware/compare_mujoco.py`). Given the same ramp, `mujoco.sysid` comes within 0.1 mrad on the follower: 5.50, 5.36 and 4.51 against 5.58, 5.47 and 4.67 on three log sets, ours closer on 31 of 42 logs by 0.09 mrad (95% interval 0.02 to 0.20), a tie within one log's noise; on the leader 9.76 against 10.18, one log ([results](benchmark/results/sysid_ramp.md)). What ActuatorID adds is finding the ramp and the delay from motion: with the limit left free, `mujoco.sysid` finds 40 rad/s² only from a start near it and stays where it started from 15, 24 or 133, so it needs a screen of candidates like the one ActuatorID runs itself. The ramp is in `actuatorid.FirmwareRamp` for any tool to use.
- In a plain MJCF, with no ramp, values fitted without it do better: in MuJoCo Menagerie's `so101.xml` the follower goes from 50.8 mrad stock to 19.5 with `library:sts3215-follower-noramp` (29.8 with the ramp-fitted values), and to 7.3 with its per-joint delay as well (6.6 with the delay in the written XML, MuJoCo 3.5 and newer); the leader 52.5 to 28.7 and 21.7 (20.6) (`validation/menagerie_plain.py`).
- Train policies with the fitted ramp (`hardware/learned_policy.py` does by default). A policy trained on our values without it tracked worse than stock on the real arm (33.4 mrad).
- A fit made with cold servos does not hold once a heavily loaded joint is warm: the leader's elbow went from 10.9 to 46 mrad two hours later (`hardware/session_2026_12_15.py`).
- Error bars are the noise of one recording, not how the arm varies. Take randomization ranges from several fits.
- One gain per joint does not cover every load, and MJX ignores MuJoCo's actuator delay.

The full list: [docs/LIMITS.md](docs/LIMITS.md).

## Related work

- [Rhoban BAM](https://github.com/Rhoban/bam) fits rich friction models for servos,
  including the STS3215, on a pendulum test rig with a gradient-free optimizer.
- [`mujoco.sysid`](https://github.com/google-deepmind/mujoco/tree/main/python/mujoco/sysid)
  fits MuJoCo model parameters with Gauss-Newton and finite-difference Jacobians.
  A head-to-head on the SO-101 is in [the simulated results](docs/RESULTS_SIM.md#head-to-head-with-mujocosysid), and one with BAM follows it.

ActuatorID.jl differs in four ways: exact derivatives through the solver, no simulator
or test rig needed to fit, a fitted command delay as part of the actuator, and a
learned friction term. Both give error bars that say when a value cannot be measured. It is validated on a real SO-101 follower and leader, with
over 900 recordings in the repository. The papers
behind each method are listed in [docs/REFERENCES.md](docs/REFERENCES.md).

## Getting help

Bugs and questions go to [GitHub issues](https://github.com/KarinaKKarinaK/ActuatorID.jl/issues).
Please include the version (`pip show actuatorid`, or `] status ActuatorID` in Julia), the arm
and servos, the command you ran, and the output of `actuatorid check` on the logs you fitted.
To share how `actuatorid calibrate` did on your arm, use the
[calibration result](https://github.com/KarinaKKarinaK/ActuatorID.jl/issues/new/choose) issue template.
Every Julia and Python function is documented, with an example, in the
[API docs](https://karinakkarinak.github.io/ActuatorID.jl/dev/).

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
| `docs/make.jl` | the API docs site (`julia --project=docs docs/make.jl`; `docs/make_python_api.py` writes its Python page) |
| `docs/make_results_chart.py` | the real-arm chart at the top of this README |
| `docs/make_figures.py` | the scoreboard chart and replay animation in docs/RESULTS_REAL.md |
| `hardware/` | serial loggers and the LeRobot converter |

See [CONTRIBUTING.md](CONTRIBUTING.md). Logs from real arms are especially welcome.
To cite, see [CITATION.cff](CITATION.cff).

## Acknowledgements and license

Validation uses the official SO-101 model by
[TheRobotStudio](https://github.com/TheRobotStudio/SO-ARM100) and the Koch arm from
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie), both Apache-2.0;
the link data in `validation/data/*/arm.toml` is derived from them. The built-in solver
follows the Tsit5 method of the [SciML](https://sciml.ai) OrdinaryDiffEq package, and automatic
differentiation is from the [JuliaDiff](https://juliadiff.org) community.

[MIT](LICENSE)
