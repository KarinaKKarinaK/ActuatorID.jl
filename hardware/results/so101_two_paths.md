Real SO-101 arms, 2026-12-14. Commands designed in MuJoCo with each set of values, played on the arm;
error to the reference path, mrad RMS. `actuatorid_6logs` and `mujoco_sysid_6logs` are fitted on the same
six logs, `mujoco.sysid` with its own delay. `mujoco_sysid_delays` is `mujoco.sysid` on two logs, given our
delays. `one_command` is what `actuatorid-calibrate --record` wrote, unchanged. The runs on the second path
and on the leader were cut short: see the number of runs.

## Follower, first path (the one of the earlier sessions)

| Commands designed with | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| plain (3 runs) | 15.5 | 17.0 | 21.4 | 23.7 | 21.0 | 13.7 | 19.1 |
| official (3 runs) | 14.1 | 14.8 | 20.3 | 21.7 | 18.8 | 12.5 | 17.4 |
| mujoco_sysid_delays (3 runs) | 2.8 | 2.9 | 11.9 | 4.9 | 4.0 | 2.1 | 5.8 |
| actuatorid_ramp (3 runs) | 2.6 | 3.4 | 3.9 | 4.7 | 3.0 | 2.2 | 3.4 |
| actuatorid_6logs (3 runs) | 2.9 | 3.6 | 4.9 | 4.4 | 3.5 | 2.6 | 3.7 |
| mujoco_sysid_6logs (3 runs) | 3.4 | 6.5 | 13.4 | 7.1 | 3.4 | 2.8 | 7.1 |
| one_command (3 runs) | 3.0 | 5.4 | 7.0 | 5.0 | 3.9 | 2.8 | 4.8 |

## Follower, second path (`PATH_SEED=8`)

| Commands designed with | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| plain (2 runs) | 15.1 | 19.7 | 23.4 | 27.7 | 13.3 | 27.6 | 21.9 |
| official (2 runs) | 13.7 | 17.2 | 21.9 | 25.2 | 11.9 | 25.0 | 19.9 |
| mujoco_sysid_delays (2 runs) | 2.9 | 3.8 | 11.0 | 5.8 | 2.4 | 4.0 | 5.7 |
| actuatorid_ramp (2 runs) | 3.2 | 3.2 | 4.5 | 4.6 | 3.2 | 4.5 | 3.9 |
| actuatorid_6logs (2 runs) | 3.1 | 3.4 | 5.5 | 4.2 | 2.4 | 3.5 | 3.8 |
| mujoco_sysid_6logs (2 runs) | 3.3 | 5.9 | 12.6 | 6.5 | 2.5 | 4.3 | 6.7 |
| one_command (2 runs) | 2.9 | 3.8 | 7.1 | 4.6 | 3.2 | 4.3 | 4.5 |

## Leader, with the fixed command design

| Commands designed with | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| plain (2 runs) | 28.0 | 18.1 | 63.0 | 33.2 | 24.1 | 12.1 | 33.9 |
| official (1 runs) | 27.3 | 16.2 | 69.3 | 32.4 | 22.4 | 11.2 | 35.3 |
| actuatorid_6logs (1 runs) | 12.6 | 6.7 | 43.5 | 12.5 | 9.1 | 4.3 | 19.8 |
| mujoco_sysid_6logs (1 runs) | 11.3 | 7.6 | 42.4 | 11.3 | 7.8 | 3.7 | 19.1 |

One run each for the tools, so a first look only: both roughly halve the stock model's error, and neither is
ahead. The elbow, which sags, is most of what is left.
