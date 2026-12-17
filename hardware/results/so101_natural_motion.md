A real SO-101 follower copying a leader moved by hand, five runs of 60 s, replayed in MuJoCo.
Error against the real arm in mrad RMS. No run here was used in a fit.

Official model as distributed

| Log | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| teleop2 | 40.5 | 15.2 | 16.1 | 25.7 | 48.4 | 37.5 | 33.0 |
| teleop3 | 37.0 | 16.5 | 16.9 | 73.0 | 53.2 | 36.2 | 43.6 |
| teleop4 | 32.8 | 22.3 | 20.7 | 53.4 | 45.9 | 36.0 | 37.1 |
| teleop5 | 29.4 | 27.9 | 21.9 | 74.6 | 39.7 | 75.1 | 49.9 |
| teleop6 | 42.5 | 19.9 | 38.1 | 32.4 | 36.1 | 55.0 | 38.8 |
| mean of 5 runs | 36.4 | 20.4 | 22.7 | 51.8 | 44.7 | 48.0 | 40.5 |

ActuatorID.jl, fitted on two step logs of the first day

| Log | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| teleop2 | 5.1 | 4.1 | 4.4 | 8.2 | 8.6 | 5.4 | 6.2 |
| teleop3 | 5.6 | 6.0 | 4.2 | 12.7 | 9.9 | 5.2 | 7.9 |
| teleop4 | 4.6 | 6.1 | 5.2 | 9.0 | 8.4 | 5.4 | 6.7 |
| teleop5 | 5.7 | 7.0 | 4.6 | 12.2 | 7.1 | 12.9 | 8.8 |
| teleop6 | 6.1 | 6.1 | 9.6 | 8.5 | 6.5 | 8.0 | 7.6 |
| mean of 5 runs | 5.4 | 5.9 | 5.6 | 10.1 | 8.1 | 7.4 | 7.4 |

ActuatorID.jl, mixed fit

| Log | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| teleop2 | 4.7 | 3.7 | 2.8 | 5.0 | 7.2 | 4.6 | 4.9 |
| teleop3 | 5.1 | 4.8 | 3.4 | 10.2 | 7.9 | 5.1 | 6.5 |
| teleop4 | 4.2 | 5.2 | 4.0 | 6.8 | 7.1 | 4.7 | 5.5 |
| teleop5 | 5.4 | 6.2 | 4.5 | 11.4 | 6.0 | 10.8 | 7.9 |
| teleop6 | 5.8 | 5.4 | 7.9 | 5.0 | 5.7 | 7.7 | 6.4 |
| mean of 5 runs | 5.0 | 5.1 | 4.5 | 7.7 | 6.8 | 6.6 | 6.2 |

mujoco.sysid, fitted on the same two step logs of the first day

| Log | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| teleop2 | 5.5 | 6.0 | 3.1 | 5.4 | 5.2 | 7.8 | 5.7 |
| teleop3 | 6.2 | 6.3 | 3.5 | 13.4 | 7.6 | 8.4 | 8.2 |
| teleop4 | 4.9 | 8.3 | 4.8 | 9.1 | 5.1 | 7.9 | 6.9 |
| teleop5 | 4.4 | 11.1 | 5.6 | 15.1 | 4.4 | 35.4 | 16.7 |
| teleop6 | 6.6 | 7.3 | 11.0 | 5.9 | 4.5 | 16.6 | 9.6 |
| mean of 5 runs | 5.5 | 7.8 | 5.6 | 9.8 | 5.4 | 15.2 | 9.4 |

mujoco.sysid, the same, given the delays fitted here

| Log | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| teleop2 | 6.9 | 3.9 | 4.7 | 6.7 | 7.8 | 5.4 | 6.1 |
| teleop3 | 7.4 | 6.3 | 4.5 | 11.1 | 9.6 | 5.1 | 7.7 |
| teleop4 | 6.1 | 6.5 | 5.2 | 7.4 | 7.6 | 5.5 | 6.5 |
| teleop5 | 6.4 | 7.7 | 4.7 | 11.5 | 6.6 | 11.4 | 8.4 |
| teleop6 | 7.0 | 6.2 | 10.6 | 6.9 | 5.9 | 7.3 | 7.5 |
| mean of 5 runs | 6.8 | 6.1 | 5.9 | 8.7 | 7.5 | 6.9 | 7.2 |

mujoco.sysid, mixed fit

| Log | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| teleop2 | 5.3 | 6.2 | 3.2 | 5.5 | 5.1 | 6.9 | 5.5 |
| teleop3 | 6.1 | 6.5 | 3.6 | 12.8 | 7.6 | 7.5 | 7.8 |
| teleop4 | 4.7 | 8.4 | 4.7 | 8.6 | 5.0 | 6.9 | 6.6 |
| teleop5 | 4.5 | 11.4 | 5.5 | 14.1 | 4.3 | 21.2 | 11.9 |
| teleop6 | 6.7 | 7.3 | 10.6 | 6.0 | 4.5 | 12.3 | 8.3 |
| mean of 5 runs | 5.5 | 8.0 | 5.5 | 9.4 | 5.3 | 11.0 | 8.0 |

mujoco.sysid, mixed fit, given the delays of the mixed fit here

| Log | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| teleop2 | 4.4 | 4.1 | 2.8 | 5.3 | 6.9 | 8.2 | 5.6 |
| teleop3 | 5.2 | 5.1 | 3.3 | 12.6 | 8.3 | 8.2 | 7.8 |
| teleop4 | 4.2 | 6.1 | 3.8 | 8.8 | 6.9 | 8.0 | 6.6 |
| teleop5 | 4.5 | 7.6 | 4.0 | 15.7 | 5.7 | 45.0 | 20.0 |
| teleop6 | 5.3 | 5.9 | 14.1 | 5.9 | 5.3 | 19.8 | 10.9 |
| mean of 5 runs | 4.7 | 5.8 | 5.6 | 9.7 | 6.6 | 17.8 | 10.2 |

mujoco.sysid, fitting its own delay (hardware/sysid_so101.py ... fit)

| Log | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| teleop2 | 6.7 | 5.9 | 6.7 | 6.8 | 8.6 | 4.6 | 6.7 |
| teleop3 | 6.9 | 7.1 | 6.1 | 12.5 | 9.8 | 4.2 | 8.2 |
| teleop4 | 5.7 | 8.7 | 6.8 | 9.1 | 8.4 | 4.8 | 7.5 |
| teleop5 | 6.6 | 9.4 | 5.7 | 12.2 | 7.1 | 10.0 | 8.8 |
| teleop6 | 7.4 | 8.6 | 12.9 | 7.3 | 6.6 | 6.2 | 8.5 |
| mean of 5 runs | 6.7 | 7.9 | 7.6 | 9.6 | 8.1 | 6.0 | 7.9 |

mujoco.sysid, mixed fit, fitting its own delay

| Log | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| teleop2 | 6.6 | 5.5 | 4.0 | 6.5 | 8.6 | 5.1 | 6.2 |
| teleop3 | 6.8 | 5.8 | 4.0 | 11.8 | 9.8 | 5.0 | 7.7 |
| teleop4 | 5.6 | 7.5 | 4.7 | 8.6 | 8.4 | 5.3 | 6.9 |
| teleop5 | 6.6 | 8.6 | 4.6 | 11.8 | 7.1 | 7.1 | 7.9 |
| teleop6 | 7.1 | 7.8 | 10.1 | 7.0 | 6.5 | 6.4 | 7.6 |
| mean of 5 runs | 6.5 | 7.0 | 5.5 | 9.1 | 8.1 | 5.8 | 7.3 |
