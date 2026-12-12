# Results on a real arm

Back to the [README](../README.md). Simulated results are in [RESULTS_SIM.md](RESULTS_SIM.md).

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
real arm followed the path. Not run yet: the arm was not connected.
