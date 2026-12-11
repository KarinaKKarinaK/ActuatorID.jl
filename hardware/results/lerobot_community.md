# SO-101 arms of other people (LeRobot datasets)

Does the fit work on arms we never touched? Five public LeRobot datasets, each recorded by a
different Hugging Face user on their own SO-101 follower, run through `actuatorid-lerobot`
(fits all chosen episodes but the last, predicts the last). Commands: `hardware/lerobot_community.sh`.

All five store joints as -100..100 over each arm's own calibrated range (the LeRobot default;
`meta/info.json` has no unit field, and the values stay within about -118..108, gripper 0..100).
So they are run with `--units normalized --range-deg 200` and **all angles are nominal**: the
mrad values are right only if a joint really spans 200 degrees. The share of error removed and
the delay do not depend on that guess. Errors are mrad RMS on the held-out episode. `kp` is the
fitted position gain (N m/rad) as the command prints it; it prints no time constant.

## Summary (five arm joints, gripper left out because it closes on objects)

| Dataset | Mean error, no model | Mean error, fitted | Share removed |
|---|---|---|---|
| RoboColosseum/so101-upright-bottle | 82.7 | 13.0 | 84% |
| RebelDot/single_so101_cubes | 58.7 | 12.3 | 79% |
| IlyaGusev/so101_pick_gum | 86.0 | 10.4 | 88% |
| youliangtan/so101-table-cleanup | 98.3 | 15.8 | 84% |
| DecisionFacts/Physical_AI_SO101_Pipe_And_Joint_Sorting_Task | 52.9 | 23.9 | 55% |
| for reference: lerobot/svla_so101_pickplace (`lerobot_dataset.md`) | 97.8 | 9.0 | 91% |

The fit beats no model on every arm joint of every dataset. "No model" is a simulator in
which the joint is where it was told to be. It is weaker than the official MuJoCo model, which
these datasets cannot be replayed in: without the joint ranges the absolute angles are unknown. DecisionFacts is the weakest: only
two episodes fitted (they are about 55 s each), and four joints keep 25 to 30 mrad of error.

## RoboColosseum/so101-upright-bottle

User RoboColosseum, v3.0, robot `so_follower`, 30 fps, normalized. Episodes 0 to 4 fitted, 5 held out.

| Joint | No model | Fitted | kp | Delay, ms |
|---|---|---|---|---|
| shoulder_pan | 16.2 | 4.1 | 50.1 | 31 |
| shoulder_lift | 119.7 | 20.5 | 14.2 | 0 |
| elbow_flex | 79.7 | 18.2 | 17.0 | 18 |
| wrist_flex | 116.9 | 13.8 | 15.2 | 12 |
| wrist_roll | 81.1 | 8.2 | 102.7 | 1 |
| gripper | 475.3 | 354.4 | 7.1 | 0 |

## RebelDot/single_so101_cubes

User RebelDot, v3.0, robot `so_follower`, 25 fps, normalized. Episodes 0 to 4 fitted, 5 held out.

| Joint | No model | Fitted | kp | Delay, ms |
|---|---|---|---|---|
| shoulder_pan | 60.2 | 4.3 | 66.9 | 22 |
| shoulder_lift | 93.4 | 38.0 | 13.5 | 0 |
| elbow_flex | 80.7 | 8.1 | 16.5 | 16 |
| wrist_flex | 29.7 | 6.3 | 19.3 | 21 |
| wrist_roll | 29.6 | 5.0 | 68.4 | 20 |
| gripper | 196.0 | 88.3 | 37.0 | 0 |

## IlyaGusev/so101_pick_gum

User IlyaGusev, v3.0, robot `so_follower`, 20 fps, normalized. Episodes 0 to 4 fitted, 5 held out.

| Joint | No model | Fitted | kp | Delay, ms |
|---|---|---|---|---|
| shoulder_pan | 73.4 | 12.5 | 27.7 | 22 |
| shoulder_lift | 129.4 | 18.6 | 9.6 | 5 |
| elbow_flex | 126.8 | 11.0 | 8.2 | 0 |
| wrist_flex | 63.2 | 5.9 | 6.4 | 0 |
| wrist_roll | 37.0 | 3.8 | 70.3 | 9 |
| gripper | 165.5 | 99.6 | 41.0 | 0 |

## youliangtan/so101-table-cleanup

User youliangtan, v2.1, robot `so101_follower`, 30 fps, normalized. Episodes 0 to 2 fitted, 3 held out
(about 28 s each).

| Joint | No model | Fitted | kp | Delay, ms |
|---|---|---|---|---|
| shoulder_pan | 36.1 | 7.8 | 59.0 | 31 |
| shoulder_lift | 104.4 | 18.2 | 16.5 | 6 |
| elbow_flex | 132.8 | 29.6 | 14.6 | 11 |
| wrist_flex | 169.6 | 19.7 | 15.9 | 24 |
| wrist_roll | 48.8 | 3.6 | 134.4 | 20 |
| gripper | 119.5 | 63.6 | 38.0 | 0 |

## DecisionFacts/Physical_AI_SO101_Pipe_And_Joint_Sorting_Task

User DecisionFacts, v3.0, robot `so_follower`, 30 fps, normalized. Episodes 0 and 1 fitted, 2 held out
(about 55 s each).

| Joint | No model | Fitted | kp | Delay, ms |
|---|---|---|---|---|
| shoulder_pan | 42.5 | 25.5 | 59.3 | 33 |
| shoulder_lift | 80.9 | 30.0 | 9.3 | 0 |
| elbow_flex | 54.5 | 28.5 | 7.9 | 24 |
| wrist_flex | 45.0 | 26.0 | 8.7 | 25 |
| wrist_roll | 41.5 | 9.4 | 76.9 | 26 |
| gripper | 145.4 | 65.7 | 28.2 | 0 |

## Tried and not used

- **dreamscale-labs/so101-pick-place**: a copy of lerobot/svla_so101_pickplace (its card lists it as
  source, and the state data of episodes 0 to 2 is identical), so not a different arm. Its fit
  (95 to 8 mrad, 92% removed) only repeats `lerobot_dataset.md`.
- **QianGroup/so101_sort_two_objects** and **G3nadh/so101_color_sort**: no `meta/info.json` at the
  path LeRobot uses, so not checked further.

## Caveats

- Angles are nominal (200 degree range assumed). Delays and kp do not depend on that guess, but
  kp does depend on the arm description (`so101.toml`), the same for every dataset.
- Several delays come out at 0 ms, mostly on shoulder_lift and elbow_flex; read those as
  "not resolved at this frame rate", as in `lerobot_dataset.md`.
- One held-out episode per dataset. Long episodes forced fewer fitted episodes for
  DecisionFacts (2) and youliangtan (3).
- Fits ran four at a time with 2 Julia threads each and took 7 to 17 minutes each, not the 5 the
  task aimed for.
