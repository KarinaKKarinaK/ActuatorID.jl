Real SO-101 whole-arm moves replayed in MuJoCo, error against the real arm in mrad RMS.
The calibration was fitted on arm_small and arm_big; arm_steps1 and arm_steps2 were kept out.

Official model as distributed

| Log | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| arm_small | 22.8 | 21.7 | 26.3 | 24.1 | 23.8 | 24.3 | 23.9 |
| arm_steps1 | 46.8 | 42.7 | 44.3 | 48.1 | 48.2 | 49.6 | 46.7 |
| arm_steps2 | 46.1 | 45.1 | 46.3 | 47.5 | 48.0 | 49.1 | 47.0 |
| arm_big | 73.2 | 74.3 | 71.5 | 74.4 | 75.4 | 76.4 | 74.2 |

Official model with the calibrated actuator values (hardware/results/so101_calibrated.toml)

| Log | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| arm_small | 5.0 | 6.8 | 8.2 | 6.1 | 3.9 | 4.0 | 5.9 |
| arm_steps1 | 5.3 | 8.6 | 11.3 | 7.3 | 4.6 | 3.8 | 7.3 |
| arm_steps2 | 5.0 | 9.1 | 10.8 | 6.9 | 4.4 | 4.0 | 7.1 |
| arm_big | 6.9 | 12.7 | 14.7 | 9.8 | 7.4 | 6.8 | 10.2 |

Official model with the values mujoco.sysid fits to the same two logs from the same start (hardware/sysid_so101.py)

| Log | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| arm_small | 4.9 | 9.4 | 8.2 | 5.2 | 4.5 | 6.0 | 6.6 |
| arm_steps1 | 5.9 | 17.9 | 14.8 | 8.0 | 5.4 | 7.5 | 11.0 |
| arm_steps2 | 5.5 | 19.0 | 15.1 | 7.9 | 5.3 | 7.4 | 11.3 |
| arm_big | 10.6 | 27.3 | 26.3 | 14.5 | 10.4 | 10.9 | 18.2 |
