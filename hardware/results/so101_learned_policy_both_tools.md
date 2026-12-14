Policies trained in MuJoCo, run on the real arm. Error of the real arm to the targets,
mrad RMS (`hardware/learned_policy.py score`).

| Policy trained in | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| actuatorid_mixed (3 runs) | 9.3 | 6.0 | 8.2 | 4.7 | 4.2 | 4.0 | 6.4 |
| mujoco_sysid_mixed (3 runs) | 11.4 | 8.4 | 13.9 | 8.1 | 5.3 | 2.6 | 9.1 |
| official (3 runs) | 26.1 | 17.2 | 30.6 | 23.6 | 28.3 | 26.2 | 25.7 |

Run in turns on 2026-12-14 (`SUFFIX=_launch sh hardware/learned_policy.sh`). `actuatorid_mixed` and
`mujoco_sysid_mixed` are fitted on the same logs, `mujoco.sysid` with its own delay, and trained the same way.
