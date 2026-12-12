# Presets: fitted values of other people's SO-101 and SO-100 arms

Actuator values fitted with `actuatorid-lerobot` on public LeRobot datasets, kept in
`python/actuatorid/presets/<arm>_<short>.toml`. Commands: `hardware/presets.sh`. Each fit uses
all chosen episodes but the last and predicts the last. A fit is shipped only if it beats
"no model" on every arm joint of that held-out episode (gripper left out: it closes on objects).

Use one in MuJoCo like the values of our own arm:

```python
from actuatorid.sim import calibrated_model, presets
print(presets())                                    # names of the shipped presets
model, delays = calibrated_model("so101_new_calib.xml", "so101_rebeldot")
```

A fit that passes that test can still give values no real arm has: those are reported here
but not shipped.

Errors are mrad RMS on the held-out episode. "No model" is a simulator in which the joint is
where it was told to be. `kp` is the fitted position gain (N m/rad) as the command prints it.

## Summary (five arm joints)

| Preset | Dataset | Mean error, no model | Mean error, fitted | Share removed |
|---|---|---|---|---|
| `so101_robocolosseum` | RoboColosseum/so101-upright-bottle | 82.7 | 13.0 | 84% |
| `so101_rebeldot` | RebelDot/single_so101_cubes | 58.7 | 12.3 | 79% |
| `so101_ilyagusev` | IlyaGusev/so101_pick_gum | 86.0 | 10.4 | 88% |
| `so101_youliangtan` | youliangtan/so101-table-cleanup | 98.3 | 15.8 | 84% |
| `so101_decisionfacts` | DecisionFacts/Physical_AI_SO101_Pipe_And_Joint_Sorting_Task | 52.9 | 23.9 | 55% |
| `so100_svla_pickplace` | lerobot/svla_so100_pickplace | 37.4 | 5.0 | 87% |
| not shipped | jccj/so100_block_in_cup | 38.5 | 12.0 | 69% |
| not shipped | 00ri/so100_battery | 33.7 | 12.7 | 62% |
| not shipped | lerobot/koch_pick_place_5_lego (Koch) | 96.1 | 24.6 | 74% |

All nine fits beat no model on every arm joint. Six are shipped. jccj and 00ri are not (see the
notes at the end), and neither is Koch (see below).

## SO-101

The five datasets of `lerobot_community.md`, rerun with the package as of version 0.11.0. The
numbers match that file to the last digit; the per-joint tables are there. All five store
joints as -100..100 over each arm's calibrated range, so they are run with
`--units normalized --range-deg 200` and **all angles are nominal**: the mrad values are right
only if a joint really spans 200 degrees. Arm description: `so101.toml`.

## SO-100

Recorded with the older LeRobot calibration (joint names `main_shoulder_pan` ...), which
stores degrees, so `--units degrees`. The scale is real, but the zero is that calibration's
zero, not the model's (shoulder_lift runs from about 50 to 190 degrees), so gravity acts on the
model at the wrong angles. No SO-100 model ships with TheRobotStudio's SO-ARM100 repository
(`Simulation/` holds only SO101), so the default arm description `so101.toml` is used, as
`lerobot.py` does for both arms. All three at 30 fps, episodes 0 to 4 fitted, 5 held out.

### lerobot/svla_so100_pickplace

LeRobot team, v3.0, robot `so100`, episodes 12 to 15 s.

| Joint | No model | Fitted | kp | Delay, ms |
|---|---|---|---|---|
| shoulder_pan | 47.9 | 3.6 | 63.3 | 22 |
| shoulder_lift | 49.4 | 5.9 | 14.3 | 18 |
| elbow_flex | 34.5 | 9.4 | 17.7 | 0 |
| wrist_flex | 36.4 | 2.6 | 11.8 | 11 |
| wrist_roll | 19.0 | 3.4 | 98.1 | 23 |
| gripper | 67.5 | 56.0 | 11.9 | 0 |

### jccj/so100_block_in_cup

User jccj, v2.1, robot `so100`, episodes 12 to 15 s.

| Joint | No model | Fitted | kp | Delay, ms |
|---|---|---|---|---|
| shoulder_pan | 31.8 | 3.9 | 60.3 | 24 |
| shoulder_lift | 76.4 | 17.9 | 79.3 | 59 |
| elbow_flex | 60.5 | 27.5 | 31.1 | 0 |
| wrist_flex | 18.3 | 6.3 | 11.9 | 16 |
| wrist_roll | 5.3 | 4.2 | 88.2 | 0 |
| gripper | 37.1 | 23.9 | 71.3 | 1 |

### 00ri/so100_battery

User 00ri, v2.1, robot `so100`, episodes 14 to 18 s.

| Joint | No model | Fitted | kp | Delay, ms |
|---|---|---|---|---|
| shoulder_pan | 13.5 | 5.3 | 58.8 | 19 |
| shoulder_lift | 52.1 | 19.4 | 102.8 | 43 |
| elbow_flex | 54.0 | 27.7 | 55.1 | 14 |
| wrist_flex | 21.3 | 8.1 | 41.8 | 11 |
| wrist_roll | 27.5 | 3.2 | 118.3 | 10 |
| gripper | 42.0 | 28.7 | 54.5 | 0 |

## Koch: tried, not shipped

`lerobot/koch_pick_place_5_lego` (v3.0, 30 fps, degrees, older calibration), episodes 0 to 2
fitted, 3 held out, with the arm description and start values of the MuJoCo Menagerie Koch
model (`validation/data/koch`, written by `validation/mujoco_arm.py`).

| Joint | No model | Fitted | kp | Delay, ms |
|---|---|---|---|---|
| shoulder_pan (base_rotation) | 108.6 | 9.2 | 97.0 | 0 |
| shoulder_lift (pitch) | 74.0 | 29.2 | 15.1 | 0 |
| elbow_flex (elbow) | 57.9 | 36.5 | 1328.7 | 0 |
| wrist_flex (wrist_pitch) | 90.3 | 30.9 | 110.0 | 0 |
| wrist_roll | 149.9 | 17.3 | 99.3 | 4 |
| gripper | 198.4 | 195.4 | 120.1 | 0 |

It beats no model on every arm joint, but the values are not physical: torque limits of 64 to 345 N m on four joints
and friction up to 38 N m on servos that stall below 1 N m, and an elbow gain of 1329.
Reasons: the Menagerie model is Alexander Koch's original arm with made-up heavy rotors
(armature 0.5) and gains (kp 100), not Koch v1.1; the datasets' zero is not the model's; and
on this arm gravity is too weak to give the torque scale, so the rotor inertia has to be given
(README limits), which `actuatorid-lerobot` cannot do (it fits it). A usable Koch preset needs
a Koch v1.1 model with real rotor inertias and a fit with the armature held fixed.

## Caveats

- Angles are nominal: SO-101 sets assume 200 degrees of range; SO-100 sets have the right
  scale but the wrong zero. Delays do not depend on either guess; kp and friction do, and
  they depend on the arm description (`so101.toml`, also used for the SO-100).
- The two SO-100 sets of other users (jccj, 00ri) give shoulder_lift gains of 79 and 103,
  against about 14 elsewhere, and longer delays (59 and 43 ms). Most likely the gain is making
  up for gravity acting at the wrong angles, so these two are not shipped: loaded into a model
  they would give a shoulder stiffer than any arm measured here.
- Several delays come out at 0 ms; read those as "not resolved at 30 fps".
- One held-out episode per dataset.
- The machine was shared with other heavy jobs: fits took about an hour each, and the first
  RoboColosseum run crashed in Julia (segmentation fault in malloc). Its rerun gave the
  published numbers.
- SO-100 datasets looked at and not used: youliangtan/so100_strawberry_grape (30 to 40 s
  episodes, and the same user as an SO-101 set), lerobot/svla_so100_stacking and
  svla_so100_sorting (same team and likely the same arm as svla_so100_pickplace).
