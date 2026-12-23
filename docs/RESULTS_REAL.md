# Results on a real arm

Back to the [README](../README.md). Simulated results are in [RESULTS_SIM.md](RESULTS_SIM.md).

## Summary

These numbers and tables were the results section of the README.

| | |
|---|---|
| **51 to 8 mrad** | error of the official SO-101 MuJoCo model against a real arm, before and after calibration (50.7 to 8.2), on 42 logs in three poses recorded a day after the fit (`hardware/second_day.sh`) |
| **39 to 5 mrad** | the same on natural motion: a leader arm moved by hand, five runs in no fit (the fit saw a sixth such run), with the servos' acceleration limit in the model |
| **16.9 to 3.8 mrad** | tracking error of a real SO-101 following a path, commands designed in the stock model and in the calibrated one |
| **4.3 against 6.3 to 6.4** | the same test from one `--record` command, against `mujoco.sysid` fitted on the same logs without the firmware ramp; on a second arm 11.6 to 12.5 against 13.3 to 14.7. Ahead in all twelve rounds |
| **Two real arms** | follower and leader, different gearboxes: 3 to 9 times less simulation error than the stock model on both |
| **One command** | from the arm, or your logs, to calibrated MuJoCo, Isaac Lab and mjlab files: `actuatorid-calibrate --record /dev/ttyACM0 --out my_arm` |
| **Within 1.1%** | in simulation, where the truth is known: gain, damping, torque limit and rotor inertia of all six SO-101 joints, from two short logs |
| **13 times faster than BAM** | on BAM's pendulum benchmark, simulated: 4.5 s against 58 s on one core, with the same accuracy, at the 0.44 mrad the encoder's rounding leaves |

> **Status.** Tested on a real SO-101 follower and leader from 2026-12-10 to 2026-12-15:
> over 900 recordings in the repository, every result on logs the fit never saw. Numbers from
> robot models running in MuJoCo are marked as simulated.

**Both tools on the same six logs** ([table](../hardware/results/compare_6logs.md)), scored on
held-out logs in MuJoCo, mrad: follower stock 47.3, `mujoco.sysid` 8.0, ActuatorID.jl **5.2**;
leader stock 42.3, `mujoco.sysid` 11.0, ActuatorID.jl **10.5**, close to a tie. `mujoco.sysid` has no
firmware ramp here; given the same ramp it is within 0.1 mrad of ours on the follower
([sysid_ramp.md](../benchmark/results/sysid_ramp.md)).

**How well `actuatorid-calibrate` works.** It picks the servos' acceleration limit on the
fitted logs, fits all logs but the last and scores the last against no model. On our leader
arm, six logs over three poses: 59.0 mrad with no model, 9.6 fitted, on a seventh log. Vary
the logs: six over three poses beat three at one pose by 13 to 31% on both arms
([table](../hardware/results/more_logs.md)). A fit made on a cold arm holds as it warms
([drift test](../hardware/results/so101_drift.md)).

<p align="center"><img src="so101_replay.gif" width="760" alt="Animated: eight seconds of a real SO-101 wrist roll following a hand-held leader arm, with the official MuJoCo model, which moves too early and overshoots, and the calibrated model, which stays on the real line"></p>

A real SO-101 following a leader arm moved by hand, replayed in MuJoCo: the 8 seconds of this run where the official model is furthest off. This run is in no fit.

<p align="center"><img src="scoreboard.png" width="860" alt="Bar charts. Left: error against the real arm on three tests, official model 50.8, 40.5 and 35.7 mrad, mujoco.sysid 12.9 and 8.0, mujoco.sysid fitting its own delay 9.1, 7.3 and 11.4, mujoco.sysid given our delays 9.1, 7.2 and 10.5, ActuatorID.jl 8.3, 6.2 and 8.6. Right: BAM's simulated pendulum rig, BAM 0.50 mrad in 58 s with 3000 trials and 2.60 mrad in 20 s with 1000, ActuatorID.jl 0.49 mrad in 4.5 s"></p>

Error of the simulated arm against the real one in MuJoCo, all joints, mrad RMS, on logs
kept out of every fit. Each row is the better of each tool's fits (step logs or mixed); the step
row is from `hardware/second_day_summary.py`, the others from the scripts named further down:

| Test on a real SO-101 | Official model | ActuatorID.jl | `mujoco.sysid` | `mujoco.sysid`, fitting its own delay | `mujoco.sysid`, given our delays |
|---|---|---|---|---|---|
| Step moves, 40 logs, three poses, recorded the day after the step-log fit | 50.8 | 8.3 | 12.9 | 9.1 | 9.1 |
| Leader arm moved by hand, 5 runs | 40.5 | 6.2 | 8.0 | 7.3 | 7.2 |
| 250 g in the gripper, 3 logs, both fitted with payload logs | 35.7 | 8.6 | not run | 11.4 | 10.5 |

**Control on the real arm** ([session](../hardware/results/so101_final_session.md)). Commands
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
([every round](../hardware/results/head_to_head.md)), mrad:

| Arm | Commands designed with | First path | Second path | ActuatorID.jl in the same rounds |
|---|---|---|---|---|
| Follower | `mujoco.sysid`, the same `--record` logs, own delay | 6.4 | 6.3 | **4.3** and **4.3** |
| Follower | [BAM](https://github.com/Rhoban/bam), its published values for this servo, nothing fitted | 4.9 | 5.4 | **4.3** and **4.0** |
| Leader | `mujoco.sysid`, the same `--record` logs, own delay | 14.7 | 13.3 | **12.5** and **11.6** |

Ours is what `actuatorid-calibrate --record` wrote, unchanged, and it is ahead in all
eighteen rounds. `mujoco.sysid` here is fitted without the firmware ramp. BAM is the closest and needs no recording, but it has values for one gearbox of
this servo, and on the elbow it is ahead of us (5.0 against 5.6 and 6.3). On six older logs with
the same motions for both tools: 3.7 and 3.8 for ours, 7.1 and 6.7 for `mujoco.sysid`
([runs](../hardware/results/so101_two_paths.md)).

A feedback policy trained in the
calibrated model tracks to 6.4 on the real arm, against 9.1 trained in the model of
`mujoco.sysid` from the same logs and 25.7 in the stock model
([three runs each](../hardware/results/so101_learned_policy_both_tools.md)). A policy trained
on six other people's arms oscillated on ours; `hardware/check_policy.py` flags such
policies in simulation before they reach the arm.

**A second robot: the SO-101 leader arm**, with lighter, mixed gearboxes. Fitted the same
way on two of its logs, scored on the other 19 in MuJoCo, mrad: stock model 44.4,
`mujoco.sysid` with its own delay 17.3, ActuatorID.jl **13.7**. The follower's values on the
leader give 41.4, so every arm needs its own fit. In these logs `fit_acceleration` finds
no acceleration limit on the leader ([fit](../hardware/results/so101leader_fit.md),
[comparison](../hardware/results/so101leader_compare.md)). Fitted on three logs both tools improve
(12.8 against 15.3). On the real leader the
margin over `mujoco.sysid` is smaller than on the follower. With both fitted on ten earlier
logs, recorded with another acceleration setting than the runs, ours was ahead on one path
and level on the other. Most of what
is left is the elbow, whose motor runs hot holding the arm up; at 57 °C its error doubled, whatever the tool
([runs](../hardware/results/so101leader_head_to_head.md)). The leader cannot carry 50 to 100 g.

**With the servos' acceleration limit.** The SO-101's servos do not jump to a new command:
they ramp toward it at about 39 rad/s². Put in front of the motors (`acceleration = 39.0` in
`fit_arm` and `simulate_arm`, `FirmwareRamp` in Python), it is the largest single gain since
the delay. The real arm repeats a move to 2.9 mrad from one day to the next
([table](../hardware/results/so101_day_to_day.md), `hardware/day_to_day.py`), so most
of the error left is in the model, not noise. Same logs, same MuJoCo replay
([table](../hardware/results/so101_compare_mujoco.md), `hardware/compare_mujoco.py`):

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
([check](../hardware/results/so101_ramp_check.md), `hardware/ramp_check.py`). The limit is the one the servos' registers
give, and it depends on them: record an arm with the Acceleration it will run with
([registers](../hardware/results/acceleration_registers.md)). `mujoco.sysid` has no
such ramp. Given the same ramp (40 rad/s²) it comes within 0.1 mrad of ours on the follower,
ours 5.50, 5.36 and 4.51 against its 5.58, 5.47 and 4.67 on three log sets, ours closer on 31
of 42 logs, a tie within noise; on the leader 10.18 against 9.76 on one log
([sysid_ramp.md](../benchmark/results/sysid_ramp.md), `benchmark/sysid_ramp/`). The rows above
are without the ramp for `mujoco.sysid`. Fits in the package's simulator: [so101_firmware_ramp.md](../hardware/results/so101_firmware_ramp.md).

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
- Log by log ([table](../hardware/results/so101_paired.md)): on the 42 step logs of the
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
  users ([results](../hardware/results/lerobot_community.md)): on an episode kept out, the
  fit removes 55 to 88% of the error of a simulator without an actuator model, on every
  arm joint of every dataset. On a wider set of 60 public arms against the stock MuJoCo model it is better on
  56, not all ([public arms](../benchmark/results/public_arms.md)). Their angles are nominal (the datasets do not give the
  joint ranges), and that baseline is weaker than the official MuJoCo model.
- One follower and one leader arm measured directly. The elbow is the weakest joint, about
  13 mrad on step moves, and one gain and one force range per joint do not cover every
  load. See [Limits](LIMITS.md).

Everything measured on the arm, with the scripts that reproduce it, is under
[In detail](#in-detail) below: single joints, the whole arm, the next
day, natural motion, payloads, the servos' own drive signal, the leader arm and a
public LeRobot dataset.

In simulation, where the true values are known, the fit recovers gain, damping, torque
limit and rotor inertia of all six SO-101 joints within 1.1% and Coulomb friction
within 2%. On BAM's pendulum rig both tools predict unseen moves to within 0.06 mrad
of the encoder's rounding; ActuatorID.jl takes 4.5 s on one core, BAM 58 s. That rig is
simulated in MuJoCo, whose way of stepping `solver = :stick_slip` copies, so it favours
us. Compared with `mujoco.sysid`, BAM, JAX and SciPy:
[RESULTS_SIM.md](RESULTS_SIM.md).

## In detail


A real SO-101 follower (Feetech STS3215 servos at 7.4 V), logged at 170 Hz. 189 logs are
in the repository: every joint moved in turn with the others held (`hardware/logs`), the
same again with the servo's own speed, load and current (`hardware/logs_telemetry`),
and the whole arm moving at once (`hardware/logs_arm` and `hardware/logs_arm2` hold the 42 of the second day,
with telemetry). Every model is fitted on some logs and scored on
logs it never saw. `hardware/fit_so101.jl` reproduces all of it; the full output is in
[hardware/results/so101.md](../hardware/results/so101.md). One encoder count is 1.53 mrad.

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

Most of the difference is the command delay, which ActuatorID.jl fits and the official
model does not have (see the next table). BAM could not be run on these logs: it fits logs from its own
pendulum test rig.

The calibrated values are in [hardware/results/so101_calibrated.xml](../hardware/results/so101_calibrated.xml),
ready to paste into the model, and as a table with error bars in
[so101_calibration.md](../hardware/results/so101_calibration.md). The official model
moves much faster than the real servo: it has a position gain of 998 N m/rad where
the arm behaves like 40 to 90, and no delay where the arm has 11 to 34 ms. The replay
delays each command itself (`hardware/replay_mujoco.py`); MuJoCo's own actuator delay
(MuJoCo 3.5 and newer, which `actuatorid.sim` now uses) gives the same errors to within
0.04 mrad once its buffer is primed with the first command.
`sh hardware/sim_to_real.sh so101_new_calib.xml` reproduces the table. The values are
from one arm at 7.4 V with the pose range of these logs; another arm, supply or
firmware setting will differ, which is what the tool is for.

**The next day, new poses.** The same values, with nothing refitted, replayed on 42
whole-arm logs recorded a day later: three poses, two of them new, and moves of random
steps as well as the steps above ([results](../hardware/results/so101_second_day.md),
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

Most of the difference to `mujoco.sysid` is the command delay, which it fits only when
asked to: set up without one it comes to 13.1 mrad. With its `SignalTransform` fitting a
delay on the predicted angles (`hardware/sysid_so101.py ... fit`) it comes to 10.0, and
handed the delays fitted here (last column, a values file as third argument) to 9.1,
against 8.2.
Without a delay the values fitted here would be worse than its own (17.0 mrad).

**Natural motion.** A leader arm moved by hand, the follower copying it
(`hardware/teleoperate.py`): five runs of 60 s that are in no fit, the kind of motion a
LeRobot recording holds ([results](../hardware/results/so101_natural_motion.md),
`sh hardware/natural_motion.sh so101_new_calib.xml`). "Mixed" fits use two step logs
and a sixth such run. The step column is the 42 logs of the second day without the two
the mixed fits saw (`hardware/second_day_summary.py`; all 42 are in the
[results](../hardware/results/so101_second_day_summary.md) too). Mean error, all joints, mrad RMS:

| Values from | Natural motion, 5 runs | Step moves, 40 unseen logs |
|---|---|---|
| Official model | 40.5 | 50.8 |
| ActuatorID.jl, step logs | 7.4 | 8.3 |
| ActuatorID.jl, mixed | 6.2 | 8.6 |
| `mujoco.sysid`, step logs | 9.4 | 13.1 |
| `mujoco.sysid`, step logs, given our delays | 7.2 | 9.1 |
| `mujoco.sysid`, mixed | 8.0 | 12.9 |
| `mujoco.sysid`, mixed, given our delays | 10.2 | 11.5 |
| `mujoco.sysid`, step logs, fitting its own delay | 7.9 | 10.0 |
| `mujoco.sysid`, mixed, fitting its own delay | 7.3 | 9.1 |

A minute of ordinary teleoperation in the fit improves natural motion by a sixth and
costs little on step moves. With a 66 to 70 g object in the gripper and no change to
the simulation, the joints that carry it are 40 to 80% further off (elbow 8 to 11 mrad
without, 13 to 18 with; `hardware/logs_payload`).

**With something in the gripper.** Fitted on the empty arm, the values are too stiff:
with about 250 g in the gripper the real joints sag far more than they predict. A
single load lets the position gain trade against other values; logs with and without a
known payload do not. `hardware/calibrate_so101_loads.jl` adds two logs with the 250 g
payload to the fit (`with_payload`) and scores both sets of values on logs in no fit
([results](../hardware/results/so101_loads.md), from the simulator of this package), mrad RMS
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
our delays and fitted on the empty arm. Fitted on the same payload logs, `mujoco.sysid`
given our delays comes to 10.5 at 250 g, and 11.4 fitting its own delay; fitted on the empty arm only, it is better
than ActuatorID.jl ([table](../hardware/results/so101_loads.md#like-for-like-with-mujocosysid-in-mujoco)). The payload does not have to be weighed: `fit_payload` tries a range of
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
([table](../hardware/results/so101_drive_check.md), `hardware/drive_check.py`). Forcing
the measured ratio into the fit doubles the error on step moves, so it is not used. No
set of values reproduces both the motion and the drive: the fitted gain and force range
describe how the joint moves, not what its controller computes. Lighter links do not
explain it either: with all link masses scaled to 40, 60 or 80% the fit leaves the
same errors.

**A second arm.** The leader of the same kit, with faster, lighter-geared servos, fitted
as a whole arm on three logs and scored on four others ([results](../hardware/results/leader_arm.md),
`hardware/fit_leader_arm.jl`): 10.2 mrad over all joints, against 52.5 without a model
and 36.5 with the follower's values. Shoulder lift and elbow are at 14 to 17 mrad. Its
links are taken to be the follower's, which is not exact.

The elbow stays the weakest joint. The servo's own telemetry shows why this model form
has a floor there: at rest the motor drive follows the position error at 3.4 to 6.1 per
radian on every joint (`hardware/drive_check.py`), a much softer law than the gain the motion needs, so the real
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

**Five more arms, from other people's public datasets.** The same command on five
LeRobot datasets, each from a different Hugging Face user's SO-101, at 20 to 30 frames per
second ([results](../hardware/results/lerobot_community.md), `hardware/lerobot_community.sh`).
On an episode kept out, mean over the five arm joints, mrad RMS (angles nominal):

| Dataset | No actuator model | Fitted | Removed |
|---|---|---|---|
| RoboColosseum/so101-upright-bottle | 82.7 | 13.0 | 84% |
| RebelDot/single_so101_cubes | 58.7 | 12.3 | 79% |
| IlyaGusev/so101_pick_gum | 86.0 | 10.4 | 88% |
| youliangtan/so101-table-cleanup | 98.3 | 15.8 | 84% |
| DecisionFacts/Physical_AI_SO101_Pipe_And_Joint_Sorting_Task | 52.9 | 23.9 | 55% |

The fit is better on every arm joint of every dataset. DecisionFacts is the weakest: its
episodes are about a minute long, so only two were fitted. "No actuator model" means the
joint is where it was told to be, a weaker baseline than the official MuJoCo model, which
these datasets cannot be replayed in without their joint ranges. Fitted delays come out at
up to 33 ms, like the 9 to 35 ms measured on the arm here, but at 0 on several shoulder
and elbow joints, where 20 to 30 frames per second is too coarse to see them. A sixth dataset,
`dreamscale-labs/so101-pick-place`, is a copy of the one below and is not counted.

**Someone else's arm, from a public LeRobot dataset.** Six teleoperated episodes of
`lerobot/svla_so101_pickplace`, fitted on four and scored on two
([results](../hardware/results/lerobot_dataset.md)). The time constants come out at 42 to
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
  ([telemetry](../hardware/results/so101_telemetry.md)), so the motors are not short of
  torque. Extra weight at the wrist: adding up to 300 g to the model changes nothing,
  because in one pose weight and gain cannot be told apart. Logs in several poses are next.
- **The servo's own settings** are in [hardware/results/so101_registers.md](../hardware/results/so101_registers.md):
  P 16 or 32, D 32, I 0, no acceleration profile set, although the response shows one.

**Is the difference bigger than the scatter between logs?** Every held-out log scored
with every set of values and compared log by log, with a 95% bootstrap interval
([table](../hardware/results/so101_paired.md), `hardware/paired_compare.py`). On the 42
step logs of the second day ActuatorID.jl is closer than `mujoco.sysid` on every log,
and closer than `mujoco.sysid` given our delays on 35 of them, by 0.8 mrad (0.5 to 1.1).
On the five teleoperation runs the values fitted on step logs alone are 0.2 mrad behind
`mujoco.sysid` given our delays on every run; the mixed fit is ahead on every run, by
1.0 mrad (0.7 to 1.2) against its best variant. Five runs are few.

**Next: a controller designed in simulation, on the real arm.** Replay error says how
well the simulated arm copies the real one, not whether something designed in
simulation works on the arm. `hardware/sim_to_real_policy.py` designs, in MuJoCo, the
commands that make the arm follow a 12 s path of fast reaching moves, once with each
set of values (official, `mujoco.sysid` with and without our delays, ActuatorID.jl
from step logs and mixed), and once sends the path itself. Inside its own model each
design follows the path to 0.1 to 1.7 mrad. `sh hardware/sim_to_real_policy.sh` plays
all six on the real arm three times in turns, and `score` reports how closely the
real arm followed the path. The results are the control table at the top of this page
(`python hardware/sim_to_real_policy.py score`).
