# Usage

Back to the [README](../README.md). The step-by-step guide for `actuatorid-calibrate` is [CALIBRATE.md](CALIBRATE.md).

## Calibrate your own arm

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
calibrated MuJoCo model), `my_arm_isaaclab.py`, `my_arm_mjlab.py` and `my_arm_genesis.py`. The first run
installs Julia, about one to two minutes once. How much to record: the default routine (about
two minutes of motion) is enough; on our follower one minute of random moves scored within 0.1 mrad
of six and a half minutes on the locked test logs, and the whole command took 75 s on 3 threads of a
Mac mini M4 (`benchmark/data_needed.py`, [results](../benchmark/results/data_needed.md)). Already have logs? `actuatorid-calibrate a.csv b.csv
... --out my_arm`. Post your before and after numbers in a
[results issue](https://github.com/KarinaKKarinaK/ActuatorID.jl/issues/new?template=results.yml);
the [guide](CALIBRATE.md) has the details.

The links default to the SO-101. For an SO-100 add `--arm so100` (from the MuJoCo Menagerie
`trs_so_arm100` model, zero moved to the middle of each joint's range as LeRobot calibrates it);
for LeKiwi's arm `--arm lekiwi`, which is the SO-101 file. `--arm koch` is the Koch (also the
default with `--servos dynamixel`), `--arm path/to/arm.toml` takes any description written by
`actuatorid.arms.from_mjcf`, and `--arm model.xml` any other arm, from its MuJoCo model
([below](#any-arm-from-its-mujoco-model)).

## Any arm, from its MuJoCo model

Give `--arm` the arm's MJCF. Every hinge joint an actuator drives is fitted, bodies without
one are merged into the link they ride on (so other joints count as locked), and the fit
starts from the same neutral servo in every joint. The logs need columns `t`,
`command_<joint>` and `angle_<joint>` (rad) under the model's joint names. The calibrated copy
of the model is written too, as with `--model`.

Worked example: the Koch, from MuJoCo Menagerie's `low_cost_robot_arm.xml`, on the simulated
Koch logs in `validation/data/koch`:

```sh
actuatorid calibrate validation/data/koch/log.csv validation/data/koch/log_slow.csv \
    --arm low_cost_robot_arm/low_cost_robot_arm.xml --out my_koch --acceleration none
```

This writes `my_koch.toml` (values under `base_rotation`, `pitch`, ...), `my_koch_model.xml`
(next to the original model, so its meshes resolve) and the exports. On these logs (the
second is kept out): 0.8 mrad held out against 18.9 for no model, kp 85 to 110 N m/rad
against the model's true 100, about 80 s on 2 threads with Julia already installed. The same from Python, to keep the files or fit a subset of joints:

```python
from actuatorid.arms import from_mjcf
arm, start = from_mjcf("low_cost_robot_arm.xml", "koch_arm.toml", names=["pitch", "elbow"])
# actuatorid calibrate a.csv b.csv --arm koch_arm.toml --start koch_arm_start.toml
```

The description `from_mjcf` writes for `low_cost_robot_arm.xml` matches the shipped
`koch.toml` to the last digit. Each fitted joint must be a hinge on its own body with its
`pos` at the body's origin; `from_mjcf` says which one is not. The neutral start is a small
STS3215 servo: for much larger servos pass a `--start` file nearer to yours.

Putting fitted values into any MJCF (joint and position actuator sharing a name) is
`write_calibrated` or `python -m actuatorid.sim model.xml out.xml values.toml`.

## Passport: one page per arm

```sh
actuatorid-passport --port /dev/ttyACM0 --model so101_new_calib.xml --out my_arm          # records one pose, about a minute
actuatorid-passport --port /dev/ttyACM0 --full --out my_arm                               # the three-pose plan, about three minutes
actuatorid-passport a.csv b.csv c.csv d.csv --out my_arm                                  # logs you have; the last is kept out
actuatorid-passport --hf-dataset user/repo --units degrees --model so101_new_calib.xml --out their_arm
```

It runs `actuatorid-calibrate` (same recording, same fit, same files: `my_arm.toml`, `my_arm.xml`, the Isaac Lab,
mjlab and Genesis files, the ranges) and then writes two more:

- `my_arm_passport.html`: one self-contained page. Arm and servos, the fitted values per joint in plain terms
  (stiffness, velocity gain, damping, friction, torque limit, delay, acceleration limit) with their standard
  errors, the error on the log kept out for no model, the stock model (`--model`), `library:sts3215-community`
  and the fit, a bar chart of those, the most moved joint over time, a "what this means" line per joint and
  the export commands.
- `my_arm_passport.toml`: the summary. Date, arm, the values with their standard errors and the held-out
  errors. `load_values` reads it and `actuatorid-drift` compares two of them.

"What this means" places each joint's delay, stiffness and friction against the middle half (25th to 75th
percentile) of the own fits of the 60 public arms in `benchmark/results/public_arms.md`, for example
`delay 27 ms, higher than the middle half of 60 public arms (0 to 10 ms)`. Those arms are teleoperation
datasets at 30 to 60 fps; logs recorded with `--port` run at 200 Hz and pin a higher stiffness, so a
stiffness above theirs is expected for your own recording. The spread ships as
`actuatorid/public_arms.toml`, made by `benchmark/public_spread.py`.

`--before old_passport.toml` adds a drift section (as `actuatorid-drift`, below). `--share` prints, and adds
to the page, the steps to contribute the passport to
[karinakk/actuatorid-values](https://huggingface.co/datasets/karinakk/actuatorid-values) as a pull request
with `hf upload ... --create-pr`. The command itself uploads nothing.

## Use measured values, nothing to record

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
versions `calibrated_model` returns the delays for `DelayedCommands` instead. MuJoCo 3.4 and
older refuse a file with the attribute ("unrecognized attribute: 'delay'"), so
`write_calibrated` (`python -m actuatorid.sim`) leaves it out there; the `my_arm.xml` fragment
that `actuatorid-calibrate` writes always has it, so remove `delay` and `nsample` by hand on an
older MuJoCo. The written file alone carries the delay: Menagerie's `so101.xml` written with
`library:sts3215-follower-noramp` and loaded back tracks the follower's held-out logs to
6.6 mrad, against 7.3 with the delay applied in Python and 19.5 with none
(`validation/menagerie_plain.py`).

Six more arms ship as presets, fitted on other people's public LeRobot datasets:
`calibrated_model(xml, "so101_rebeldot")`, and `presets()` lists them
([how well each fits](../hardware/results/presets.md)).

## Calibrated with LeRobot already

**Ran `lerobot-calibrate` on the arm?** Give its id and nothing else needs setting up:

```sh
actuatorid-calibrate --record /dev/ttyACM0 --lerobot-robot so101_follower --lerobot-id my_arm --out my_arm
```

The calibration JSON is read straight from LeRobot's folder (`~/.cache/huggingface/lerobot/calibration/robots/so_follower/my_arm.json`,
or `HF_LEROBOT_CALIBRATION`, `HF_LEROBOT_HOME`, `HF_HOME`; `--calibration-dir` for a custom
`--robot.calibration_dir`). It gives the servo ids, and the recording stops before anything moves
if a servo's stored limits differ from the file: another arm, or a calibration LeRobot has not
written yet. With LeRobot files instead of `--record` it fills in `--range-deg`. Leaders:
`--lerobot-robot so101_leader`. LeRobot itself is not needed. Inverted joints (`drive_mode` 1)
are not supported yet. LeRobot has no actuator settings for its simulated robots, so the
values go to MuJoCo, Isaac Lab and mjlab as above.

## Values library, no arm at hand

Measured values per servo model and arm role, from the published fits in `hardware/results`:

```sh
actuatorid-export library                                   # list them, with source and held-out error
actuatorid-export isaaclab library:sts3215-follower --dt 0.005 > so101_actuators.py
```

```python
from actuatorid import library
values = library.get("sts3215", role="leader")    # or "library:sts3215-leader" wherever a values file goes
```

Each entry is a values file as `actuatorid-calibrate` writes it, plus a `[metadata]` table.
The files live in `python/actuatorid/library/`. The same files are on the Hugging Face Hub as
[karinakk/actuatorid-values](https://huggingface.co/datasets/karinakk/actuatorid-values).

To see how close an entry is to your arm, calibrate with `--compare`. The table then scores the
entry, unfitted, on the log kept out, next to your own fit:

```bash
actuatorid-calibrate --record /dev/ttyACM0 --out my_arm --compare library:sts3215-follower
```

On our leader's test log the follower entry gave 22.2 mrad, the leader's own fit 7.0 and no model
76.3: an entry from another arm role is a start, not a substitute for a fit.

`--compare` also takes a MuJoCo model file, such as `so101_new_calib.xml` or MuJoCo Menagerie's
`so101.xml`. The log kept out is then replayed in MuJoCo with the model as it is (its own gains,
timestep, contacts and control ranges), and the column is the stock model's error. Needs
`pip install "actuatorid[mujoco]"`. The log's angles must be in the model's frame: with a public
dataset recorded before LeRobot 0.2 they are not, and the table says so when the angles leave the
model's joint ranges.

```bash
actuatorid-calibrate --hf-dataset user/repo --units degrees --compare so101_new_calib.xml --out my_arm
```

`library:sts3215-community` is for an SO-100 or SO-101 follower nobody measured. Per joint and
value it is the median of `--hf-dataset` fits of 52 public LeRobot datasets, one per Hub user
(apache-2.0; list in its `[metadata]`; 31 recorded with LeRobot before 0.2 and mapped to the
model's zeros), and the acceleration limit is the most common one among the arms that chose
one. Scored leave-one-out (each arm's held-out episode, values from the other 51), its median
error is 27.9 mrad against 36.0 for `library:sts3215-follower`, better on 42 of the 52 arms;
counting our follower as one more arm gave 28.0 (`benchmark/community_library.py`). The datasets are 30 to 60 fps teleoperation
with contact, so kp of shoulder_lift and elbow_flex is loosely pinned. A start, not a fit.
Rebuild it and the leave-one-out number with `benchmark/community_library.py`.

The entry grows as new public datasets appear: once a month `.github/workflows/community.yml`
searches the Hub (LeRobot tag, SO-100/SO-101, permissive license, 30 fps or more, 4 episodes or
more, degrees proven from the data), fits up to 20 new datasets, leaves out any arm whose own fit
misses its held-out episode by more than 3 times the others' median, and opens a pull request with
the new list and leave-one-out table; nothing changes until a person merges it. The list is
`benchmark/community_datasets.txt`. Locally, a dry run (no files written):
`cd python && python ../benchmark/community_library.py --fits fits --discover --max-new 2`;
add `--write` to update the list and the toml.

## Fit a LeRobot dataset

**Have your own arm, or a LeRobot dataset of it?** Fit its values in one command. The
first fit installs Julia, about one to two minutes once:

```sh
pip install "actuatorid[lerobot]"
actuatorid-lerobot file-000.parquet --units normalized --range-deg 200 --out my_arm --model so101_new_calib.xml
```

It fits all episodes but the last, prints the error on the last one, and writes
`my_arm_model.xml`, a calibrated copy of the model with the delays in it.
[Try both in Colab](https://colab.research.google.com/github/KarinaKKarinaK/ActuatorID.jl/blob/main/notebooks/quickstart.ipynb), about ten minutes, no install: paste the name of your own LeRobot dataset into the form to fit your arm.

**A dataset on the Hugging Face Hub, no arm at hand?** Name it:

```sh
actuatorid-calibrate --hf-dataset user/repo --units degrees --episodes 0 1 2 3 --out my_arm
actuatorid-calibrate --hf-dataset user/repo --units normalized --range-deg 200 --out my_arm
```

Only `meta/` and the data files of those episodes are downloaded (no videos), from v2.x and
v3 datasets alike. The dataset's `robot_type` must be an SO-100 or SO-101 and its `action` and
`observation.state` joints the six of the arm, else it stops and says why. Episodes 0 to 3 by
default; the last one given is kept out and scored. `--units` has no default here because
`meta/info.json` does not record it: joint names like `main_shoulder_pan` come from LeRobot
before 0.2, which stored degrees; names like `shoulder_pan.pos` from LeRobot 0.2 and later,
which stores -100 to 100 over each joint's calibrated range unless the robot had `use_degrees`.
Normalized data with values past 100 in `meta/stats.json` is refused. For normalized data the
range is the arm's own and is not in the dataset: a wrong `--range-deg` scales the angles, and
so the fitted stiffness and gains, but not the delay.

**Recorded with LeRobot before 0.2?** Those datasets (`main_` joint names, before mid-2025) put each
joint's zero with the arm stretched out, not mid-range as LeRobot 0.2 and `so101_new_calib.xml` do, so
shoulder_lift and elbow_flex land outside the model's ranges. `--calibration auto` (the default) maps
them to the model's zeros (shoulder_lift 90 minus the stored angle, elbow_flex the stored angle minus 90,
wrist_roll plus 2.8 deg) only when the names say old and the data fits the ranges only once mapped, and
prints what it did. `--calibration old` forces the map, `--calibration new` keeps the data as stored.
`actuatorid-check` reports which convention it finds and takes the same option.

**A Koch dataset?** Add `--servos dynamixel`: the fit then uses the Koch of `koch.toml` (MuJoCo
Menagerie's `low_cost_robot_arm.xml`), and the dataset's `robot_type` must be `koch` or `koch_follower`.

```sh
actuatorid-calibrate --hf-dataset user/koch_repo --servos dynamixel --units degrees --calibration old --out my_koch
```

`--calibration old` maps LeRobot before 0.2's Koch angles to that model (pitch the stored shoulder_lift
minus 90, elbow the stored elbow_flex minus 90, wrist_pitch and gripper the stored angle negated; see
`actuatorid/convention.py`). Many Koch logs rest past the model's pitch and elbow limits (it is Alexander
Koch's arm, not LeRobot's v1.1), so `auto` often cannot tell and keeps the data as stored: pass `old`.
LeRobot 0.2's Koch datasets have no known place in that model.

### Check a dataset first

Some data problems no fit can fix. `actuatorid-check` looks for them in plain Python, no Julia:

```sh
actuatorid-check --hf-dataset user/repo --model so101_new_calib.xml   # first 10 episodes; --episodes to choose
actuatorid-check file-000.parquet
actuatorid-check log1.csv log2.csv
```

Per joint it compares `action` (the leader) with `observation.state` (the follower) and grades each item OK, WARN or FAIL:

| Item | WARN | FAIL |
|---|---|---|
| units (degrees proven by a value past 100; radians if none past 3.2) | not provable | |
| range gap: command beyond the follower at an end, offset taken out | 5 deg | 10 deg |
| at limit: follower still at its extreme, command over 3 deg beyond | 2% of samples | 10% |
| offset: median of state minus command while still | 3 deg | 10 deg |
| delay: lag from the cross-correlation of the velocities | over 300 ms or weak | follower leads by a frame |
| `--model`: samples past the joint range by 0.05 rad | 5% | 50% |

The gripper is never FAIL, since grasping holds it short of its command. The lag includes the servo's
response, so it reads higher than the fitted delay. The exit code is 1 if any item is FAIL. On
maeste/record-test2-clean, the leader's wrist_flex reaches 103 deg while the follower stops at 79: a FAIL
on range gap and at limit, which is why that joint barely fits.

## Isaac Lab, mjlab, Genesis and domain randomization

**Training in Isaac Lab, mjlab, Genesis, or with domain randomization?** The same values, without Julia:

```sh
actuatorid-export isaaclab my_arm.toml --dt 0.005 > my_arm_actuators.py   # one DelayedPDActuatorCfg per joint
actuatorid-export isaaclab my_arm.toml --kind delayed_implicit             # or PD in the solver; or --kind bam
actuatorid-export mjlab my_arm.toml --dt 0.005 > my_arm_mjlab.py           # mjlab, delay as its command lag
actuatorid-export genesis my_arm.toml --dt 0.005 --acceleration 39 > my_arm_genesis.py   # Genesis setters, delay and ramp
```

In Genesis, after `scene.build()`:

```python
from my_arm_genesis import Commands, apply
dofs = apply(arm)                                   # arm = scene.add_entity(gs.morphs.MJCF(...))
commands = Commands(start=arm.get_dofs_position(dofs))
while running:
    arm.control_dofs_position(commands(action), dofs)   # once per scene.step()
    scene.step()
```

| Fitted | Isaac Lab (`delayed_pd`) | Genesis | MuJoCo |
|---|---|---|---|
| `kp` | `stiffness` | `set_dofs_kp` | position actuator `kp` |
| `kv` | `damping` | `set_dofs_kv` | position actuator `kv` |
| `limit` | `actuator_effort_limit` (`joint_effort_limit` for `delayed_implicit`) | `set_dofs_force_range(-limit, limit)` | `forcerange` |
| `damping` | `viscous_friction` | `set_dofs_damping` | joint `damping` |
| `friction` | `friction` | `set_dofs_frictionloss` | joint `frictionloss` |
| `armature` | `armature` | `set_dofs_armature` | joint `armature` |
| `delay` | `min_delay`, `max_delay`, physics steps | `Commands`, steps of `dt` | actuator `delay` |
| `acceleration` | `FirmwareRamp` in the file | `FirmwareRamp` inside `Commands` | `actuatorid.FirmwareRamp` |

- Units are SI throughout: N m/rad, N m s/rad, N m, kg m^2, s. Gains are joint-space
  torques, not the servo's register values, so no unit conversion is needed.
- Both PD laws are kp * (target - q) - kv * v, clipped at the limit. Isaac Lab's
  `delayed_pd` and Genesis compute it explicitly each physics step (Genesis each
  substep); `delayed_implicit` and MuJoCo put it in the solver. At large `kv` or `dt` the
  explicit form can ring where the implicit one does not: keep `dt` at 5 ms or less.
- Neither has a firmware ramp. The file carries a torch `FirmwareRamp` with the same
  math as `actuatorid.FirmwareRamp` when `--acceleration` is given or the values file has
  one. In Isaac Lab, ramp the targets in an action term's `apply_actions`, which runs once
  per physics step, with `timestep` = `sim.dt`.
- Genesis has no actuator delay, so `Commands` holds each joint back by its own number of
  steps. Delays are rounded to whole steps of `dt`: pass the `dt` the scene runs at.
- The Isaac Lab export is checked against the Isaac Lab sources, not run in Isaac Lab. The
  Genesis export was run in Genesis 1.6.0 on a six-joint chain with the SO-101 joint
  names (`python python/test_genesis.py`), not on the full SO-101 model.

```python
from actuatorid.export import load_ranges, sample, set_values
delays = set_values(model, sample(load_ranges(), rng))   # at each reset: a draw from the range real SO-101 fits span
```

The shipped ranges span three fits of one real arm: step moves, teleoperation and a
250 g payload. `actuatorid-export ranges a.toml b.toml ...` makes them from your own fits.

### Ranges from one fit

`actuatorid-calibrate` also writes `my_arm_ranges.toml`: every value -/+ 2 standard errors
(`--ranges-k` sets the 2, 0 skips the file), clamped at 0. The standard errors come from the
final Jacobian of the fit, with the residual's own autocorrelation accounted for
(Newey-West), since neighbouring samples of a log err alike and the plain
sigma^2 (J'J)^-1 would come out too narrow. A value the logs do not pin down gets its own
size as the error.

```python
from actuatorid import ranges
spread = ranges.load("my_arm_ranges.toml")
delays = set_values(model, ranges.sample(spread, rng))   # at each reset
```

Error bars alone run narrow, and miss how much the values move from log to log. So with
3 or more logs to fit on, `actuatorid-calibrate` also fits each log alone, starting from
the joint fit's values, and widens every range to also hold the mean -/+ 2 sample standard
deviations of those per-log values (`ranges.from_logs`). `--no-ranges-per-log` skips it.

On simulated logs of known values (4 logs of 5 s, 6 runs):

| Noise | Error bars alone | With the per-log spread | Median width, against error bars alone |
|---|---|---|---|
| white | 87% of true values | 91% | 1.3 |
| drifting over 0.1 s, values moving 5% from log to log, scored on a new log | 76% | 94% | 1.3 |

The per-log fits took about 12 s next to 4 to 5 s for the joint fit there. They cover only
the variation between the logs you recorded, not other days, loads or arms: other fits of
the same arm have landed 2 to 9 standard errors away. For that, widen them
(`--ranges-k 4`) or use ranges from several fits.

## Check an arm again later

**Recording again weeks later?** `actuatorid-lerobot new.parquet ... --check my_arm.toml`
replays the new episodes with the saved values and flags any joint whose error grew by
more than half: a worn servo, a loose horn or a changed calibration. Given values from
another user's arm, it flagged three of five joints at 3 to 24 times their error.

### Before a session: is the arm still the one you calibrated?

```sh
actuatorid-calibrate --record /dev/ttyACM0 --quick --compare my_arm.toml --out today
```

`--quick` records one pose instead of three: three logs to fit and one to test, 50 s of
motion, about a minute and a half with the moves between them, then the fit. With `--compare`
the table scores `my_arm.toml` on today's test log next to today's fit, and a second table gives
the % change of every value (kp, kv, damping, friction, limit, delay, armature, the acceleration
limit) against `my_arm.toml`. A change is marked drift only when it is larger than 2 standard
errors of today's fit, so noise is not called drift, and also large enough to matter: above 15%
for the gains, friction, damping, limit and armature, above 3 ms for the delay
(`drift.compare(..., relative=0.15, delay=0.003)`); `?` means today's fit has no finite error
bar for that value (the acceleration limit never has one).

Be careful with what a quick log can say. Its error bars are wider than the full plan's (less
data, one pose), so a small real change can hide inside them: no drift mark means "no change this log
can see", not "no change". One pose also pins gravity-dependent values less well, so a value can
move only because the pose differs from the ones `my_arm.toml` was fitted on. The compared file
has no error bars of its own, so its own error counts as drift too. In a simulated quick check (SO-101 links, library
values, 1 mrad noise) with wrist_flex friction raised 60% and elbow_flex delay raised 8 ms, both were
marked drift and nothing else was, with two noise seeds. Without the 15% and 3 ms floors, two
unchanged delays were marked too (shoulder_pan +0.5 ms, gripper +1.9 ms): one fit's error bars
are on the narrow side, so the floors are what keep small changes from being called drift. Trust the held-out errors
first: if `my_arm.toml` scores about as well as today's fit on today's log, the arm is the one
you calibrated. If a joint is marked drift and its held-out error also grew, recalibrate with the
full plan.

### Drift since an earlier fit, from a script

```sh
actuatorid-drift my_arm_passport.toml today_passport.toml               # two files, no fitting, no Julia
actuatorid-drift my_arm.toml --logs a.csv b.csv c.csv d.csv --out today  # fits today's logs first
```

A table of every value both files have (`n/a`: no finite error bar, not judged), then one line per value
that moved and a summary, for example:

```
Drift since 2026-12-15 (3 sigma band)
  joint       value         unit     before  after  change  verdict
  ----------  ------------  -------  ------  -----  ------  -------
  elbow_flex  kp            N m/rad      17   18.5     +9%  drift
  elbow_flex  delay         ms         12.5     13     +4%  ok
  wrist_flex  kp            N m/rad      20   20.1     +0%  ok
  wrist_flex  delay         ms           10     18    +80%  drift
  wrist_flex  friction      N m        0.11   0.12     +9%  n/a
  wrist_flex  acceleration  rad/s^2      40     40     +0%  n/a

elbow_flex: kp 9% higher than on 2026-12-15 (18.5, was 17; beyond the 3 sigma band)
wrist_flex: delay 8.0 ms longer than on 2026-12-15 (18 ms, was 10 ms; beyond the 3 sigma band)
2 of 4 values with error bars drifted; 2 without error bars not judged
```

The exit code is 1 if a value drifted and 0 if none did, so `actuatorid-drift ... || echo recalibrate` works
in a script (2 for a usage error such as a missing file). The rule is `drift.compare`, as above: a change counts when it is beyond `--sigmas` (default 3)
standard errors and above `--relative` (default 15%) or `--delay-ms` (default 3 ms). A passport file keeps
its fit's standard errors, so between two passports the band is both errors combined, as in ActuatorID.jl's
`drift(before, after)`; a plain values file has none, so only today's count. The earlier fit's date comes
from the passport, or from the file's last change. Values with no finite error bar (the acceleration limit,
or a value the logs do not pin down) are listed as not judged.

## Firmware-emulating model (Feetech, opt-in)

The default model is a delayed PD controller, which every simulator has. The firmware model instead
runs the STS3215's own position loop at its 1 kHz tick in whole encoder counts: dead zone, `P * e / 4 + D * de / 8`,
start-force bias, torque limit and the acceleration ramp, all from the servo registers. Only the motor and
friction are fitted (`tau`, `kemf`, `damping`, `friction`, `limit`, `delay` per joint, one shared rotor inertia).

```
actuatorid-calibrate logs/*.csv --actuator firmware --out my_arm                        # SO-101 follower registers
actuatorid-calibrate logs/*.csv --actuator firmware --registers my_registers.toml --out my_arm
```

`my_registers.toml` lists the registers to change, one value per joint; the rest keep the SO-101
follower's (`hardware/results/so101_registers.md`):

```toml
P = [8, 16, 16, 8, 8, 8]
dead_cw = [3, 3, 3, 3, 3, 3]
dead_ccw = [3, 3, 3, 3, 3, 3]
```

CSVs with `voltage_<joint>` columns (`--record --telemetry`) give the measured supply voltage to the fit.
It writes `my_arm.toml` only (`model = "firmware"`, a `[registers]` table, one `[[joint]]` per joint).
There is no `.xml`, Isaac Lab, mjlab, Genesis or ranges file: those simulators have no such loop, and
`load_values` refuses the file with that reason; `actuatorid-export` refuses it and names the two ways to
simulate it in MuJoCo (below). `--model` and `--acceleration` are refused with it too (the ramp comes from the registers).

From Python:

```python
import actuatorid

result = actuatorid.fit_firmware("so101.toml", logs, start, registers={"P": [8, 16, 16, 8, 8, 8]})
actuatorid.save_firmware(result, "my_arm.toml")
fitted = actuatorid.load_firmware("my_arm.toml")
angles = actuatorid.simulate_firmware("so101.toml", fitted["joints"], log["t"], log["commands"], registers=fitted["registers"])
```

### In MuJoCo, for training and running policies

The loop runs next to the physics, not in the model file. `actuatorid.sim.firmware_controller` (plain
numpy, no Julia) turns each joint's actuator into a torque motor and sets its torque from the position
targets before every `mj_step`:

```python
import mujoco
from actuatorid.sim import firmware_controller

model = mujoco.MjModel.from_xml_path("so101_new_calib.xml")
model.opt.timestep = 0.001                   # the loop ticks at 1 kHz: 1 ms, or 1 ms / n
data = mujoco.MjData(model)
control = firmware_controller(model, "my_arm.toml")
while running:                               # e.g. inside a gym env's step()
    control(data, targets)                   # rad, in the file's joint order; held between calls
    mujoco.mj_step(model, data)
control.reset(data)                          # after every mj_resetData
```

Each joint needs a MuJoCo joint and actuator of the same name (`names=` picks a subset). The joint gets
the fitted armature, damping plus `kemf` (so MuJoCo integrates the back-EMF implicitly) and friction loss;
the motor torque is `clamp(tau * duty - kemf * v, ±limit)` at the nominal voltage. With MuJoCo's Euler
integrator it matches `simulate_firmware` to 2e-16 rad over 1.2 s on two independent hinges
(`python/test_firmware_sim.py`). On an arm the rigid-body dynamics are MuJoCo's, and friction is MuJoCo's
friction loss where `simulate_firmware` smooths it with `tanh`, so the two then differ by more than rounding.

[sim2servo](https://github.com/KarinaKKarinaK/sim2servo) runs the same loop in C++ in its MuJoCo backend:
`Robot("so101", model="so101_1ms.xml", firmware="my_arm.toml")` or `sim2servo run --firmware my_arm.toml`.

What it gives, on our SO-101 follower (`benchmark/results/firmware.md`): 0.6 to 0.8 mrad less error than
the default model on the locked test logs of two sessions, and after a register change with no refit,
6.7 to 7.0 mrad against 20.6 for P halved, 5.1 to 5.2 against 6.2 to 6.4 for D doubled, 4.5 against 5.1
for a dead zone of 3 (one run per setting). The fit is slower, and both models leave the same 17 to 20 mrad
on the follower's shoulder_lift in one test log.

## Compare a real log with the simulation

Does the simulation match the arm, and if not, is it the servo model or a calibration
mistake? `actuatorid compare` lines the two up and says per joint (no Julia):

```sh
actuatorid compare real.csv sim.csv                                  # two logs, columns t and angle_<joint>, rad
actuatorid compare real.csv --model my_arm_model.xml                 # replay real.csv's commands in a model
actuatorid compare real.csv --model so101_new_calib.xml --values my_arm.toml
```

```
  joint     error  lined up  lag  offset   gain  likely cause
             mrad      mrad   ms     deg
  --------  -----  --------  ---  ------  -----  --------------------
  turn        114       112   25    -2.2   0.60  scale x0.60
  shoulder    424       424   25    -0.0  -1.00  sign flipped
  elbow        69        70   24    +4.0   1.00  zero off by +4.0 deg

the real arm lags the simulation by 25 ms overall; check: turn, shoulder, elbow
```

- The time offset comes from cross-correlating joint velocities, so an angle offset does not
  move it. `lag` per joint is how much later the real joint moves: an unmodelled delay.
- `offset` is the median real minus simulated angle once lined up. Over 0.05 rad (2.9 deg),
  and larger than the error left once it is removed, it is flagged as a zero error: the arm's
  calibration (LeRobot's, or the servo's own) and the model put that joint's zero in different
  places. A negative gain is a flipped sign, a gain outside 0.8 to 1.25 a unit or gear mistake.
- The table above is the made-up case in `python/test_helpers.py`: the real log 25 ms late,
  `turn` moving 0.6 as far, `shoulder` flipped, `elbow` 4 deg off.
- Exits 1 when a joint is flagged, for scripts. From Python:
  `actuatorid.compare.compare(real, sim)` returns the numbers, `table(...)` the text.

## In your own MuJoCo step loop

`Servos` puts fitted values into any `MjModel` and applies the delay, firmware ramp and
load-dependent gain each step, so your own sim code needs three lines (no Julia):

```python
from actuatorid import Servos
servos = Servos(model, "my_arm.toml")      # any model whose joints and position actuators carry the fitted names
servos.reset(data)                         # after every reset: holds the current pose
while running:
    servos(data, action)                   # rad, in servos.names order
    mujoco.mj_step(model, data)
```

The delay goes into MuJoCo's own actuator delay when the model was compiled with a buffer for
it (`calibrated_model`, MuJoCo 3.5+), else `Servos` holds the commands back itself; both runs
match to under 1 mrad (`python/test_helpers.py`). For domain randomization, a new draw at each
reset:

```python
from actuatorid import ranges
spread = ranges.load("my_arm_ranges.toml")
servos.reset(data, values=ranges.sample(spread, rng))
```

A firmware-model fit runs with `firmware_controller` instead (below).

## Python

```python
import actuatorid
log = actuatorid.load_log("wrist_roll.csv")            # columns t, command, angle
result = actuatorid.fit(log, stiff=True)               # a Feetech or Dynamixel servo
predicted = actuatorid.simulate(result, log["t"], log["command"], angle0=log["angle"][0])
arm = actuatorid.fit_arm("arm.toml", [arm_log], start)  # whole arm; arm["mujoco_xml"] goes into the model
```

**How long the first fit takes.** Measured with `python benchmark/startup.py` (Apple M5,
Julia already installed, 4 threads, 2026-12-18):

| | first run (empty Julia depot) | every later run |
|---|---|---|
| install and precompile the Julia packages | 48 s (28 s of it precompiling) | 0 s |
| start Julia, `using ActuatorID` | 3 s | 1 s |
| compiling on the first `fit` and first `fit_arm` | 4 s | 3 s |
| the fits themselves (one joint, one SO-101 arm) | 5 s and 7 s | 5 s and 7 s |

So the wait is the one-time install. After that a new Python process spends about 4 s
starting and compiling before the fits: the whole-arm fit is compiled when the package is
precompiled (`src/precompile.jl`).
Without Julia on PATH, juliapkg also downloads it on the first run (230 MB, about 25 s here).

## Julia

<p align="center"><img src="explore.png" width="760" alt="Interactive page: commanded, measured and modelled joint angle over eight seconds, with one slider per parameter and the RMS error"></p>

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
| `fit_firmware`, `simulate_firmware`, `FirmwareRegisters` | the opt-in firmware model of a Feetech servo, see above; `save_firmware`, `load_firmware`, `load_registers` for its files; `actuatorid.sim.firmware_controller` runs it in MuJoCo |

No log yet? `julia --project examples/quickstart.jl` makes one with known values and fits it.
