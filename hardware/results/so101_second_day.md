Real SO-101 whole-arm moves of 2026-12-11 replayed in MuJoCo, error against the real arm in mrad RMS.
All fitted values are from two logs of 2026-12-10 in the mid pose; nothing here was used in a fit.

Official model as distributed

| Log | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| mid_big | 74.1 | 75.3 | 72.3 | 74.5 | 75.7 | 76.7 | 74.8 |
| mid_random1 | 61.9 | 38.0 | 45.7 | 60.3 | 54.7 | 34.7 | 50.3 |
| mid_random2 | 56.1 | 45.2 | 49.3 | 53.0 | 58.0 | 53.1 | 52.6 |
| mid_random3 | 53.3 | 39.5 | 52.8 | 52.8 | 62.4 | 51.0 | 52.4 |
| mid_small | 22.9 | 21.9 | 26.1 | 24.1 | 23.8 | 24.0 | 23.8 |
| mid_steps1 | 46.8 | 44.6 | 45.6 | 47.7 | 48.2 | 48.7 | 47.0 |
| mid_steps2 | 46.6 | 44.5 | 45.4 | 47.7 | 48.3 | 49.0 | 47.0 |
| high_big | 76.6 | 87.7 | 75.7 | 75.0 | 75.6 | 76.8 | 78.0 |
| high_random1 | 62.3 | 38.8 | 45.8 | 60.2 | 54.5 | 34.5 | 50.4 |
| high_random2 | 56.6 | 47.0 | 49.7 | 53.0 | 58.1 | 52.8 | 53.0 |
| high_random3 | 54.1 | 42.5 | 52.2 | 52.8 | 62.4 | 50.9 | 52.8 |
| high_small | 23.7 | 24.9 | 26.4 | 24.1 | 23.9 | 24.4 | 24.6 |
| high_steps1 | 48.7 | 50.9 | 47.2 | 47.8 | 48.3 | 48.6 | 48.6 |
| high_steps2 | 48.7 | 50.6 | 47.2 | 48.0 | 48.2 | 48.5 | 48.6 |
| side_big | 74.1 | 74.0 | 72.4 | 74.0 | 75.4 | 76.5 | 74.4 |
| side_random1 | 62.0 | 37.8 | 46.1 | 60.2 | 54.6 | 34.5 | 50.3 |
| side_random2 | 56.6 | 45.1 | 49.5 | 53.5 | 58.1 | 52.7 | 52.8 |
| side_random3 | 53.9 | 39.8 | 53.0 | 53.5 | 62.1 | 51.0 | 52.6 |
| side_small | 23.3 | 21.9 | 27.0 | 24.6 | 23.7 | 24.3 | 24.2 |
| side_steps1 | 47.3 | 44.1 | 46.0 | 47.4 | 48.2 | 48.6 | 46.9 |
| side_steps2 | 47.4 | 44.3 | 45.9 | 47.6 | 48.0 | 48.8 | 47.0 |
| mean of 21 logs | 52.2 | 45.6 | 48.6 | 51.5 | 53.0 | 48.1 | 50.1 |

Official model with the calibrated actuator values (hardware/results/so101_calibrated.toml)

| Log | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| mid_big | 7.0 | 12.9 | 14.6 | 9.9 | 7.3 | 6.8 | 10.2 |
| mid_random1 | 5.6 | 8.6 | 14.5 | 8.7 | 3.4 | 2.9 | 8.3 |
| mid_random2 | 5.6 | 9.0 | 13.8 | 8.6 | 4.2 | 3.5 | 8.2 |
| mid_random3 | 5.7 | 8.0 | 15.5 | 7.9 | 4.2 | 3.5 | 8.5 |
| mid_small | 4.9 | 6.9 | 8.1 | 5.9 | 4.2 | 4.0 | 5.8 |
| mid_steps1 | 5.1 | 8.5 | 10.8 | 7.0 | 4.4 | 4.0 | 7.1 |
| mid_steps2 | 5.3 | 8.4 | 10.9 | 7.1 | 4.5 | 3.9 | 7.1 |
| high_big | 9.7 | 17.4 | 15.4 | 10.0 | 7.3 | 7.1 | 11.8 |
| high_random1 | 6.2 | 10.3 | 14.8 | 8.5 | 2.9 | 3.1 | 8.7 |
| high_random2 | 6.1 | 11.6 | 14.1 | 8.7 | 4.3 | 3.6 | 8.9 |
| high_random3 | 6.5 | 10.4 | 15.8 | 7.8 | 4.6 | 3.3 | 9.1 |
| high_small | 4.3 | 7.2 | 8.2 | 5.9 | 4.2 | 3.6 | 5.8 |
| high_steps1 | 5.8 | 11.1 | 11.1 | 7.0 | 4.4 | 3.8 | 7.8 |
| high_steps2 | 5.7 | 11.1 | 11.1 | 7.3 | 4.5 | 3.8 | 7.8 |
| side_big | 6.8 | 13.0 | 14.8 | 9.7 | 7.5 | 6.7 | 10.3 |
| side_random1 | 5.7 | 8.7 | 14.9 | 9.4 | 3.2 | 2.8 | 8.5 |
| side_random2 | 6.0 | 8.8 | 14.0 | 9.4 | 4.2 | 3.7 | 8.5 |
| side_random3 | 5.9 | 7.9 | 15.8 | 8.7 | 4.6 | 3.5 | 8.7 |
| side_small | 4.4 | 6.7 | 8.6 | 6.5 | 3.7 | 3.6 | 5.9 |
| side_steps1 | 4.9 | 8.3 | 11.2 | 7.3 | 4.3 | 3.9 | 7.1 |
| side_steps2 | 4.9 | 8.3 | 11.0 | 7.4 | 4.2 | 3.8 | 7.1 |
| mean of 21 logs | 5.8 | 9.7 | 12.8 | 8.0 | 4.6 | 4.0 | 8.2 |

Official model with the values mujoco.sysid fitted to the same two logs (hardware/results/so101_sysid.toml)

| Log | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| mid_big | 10.7 | 27.6 | 26.8 | 14.7 | 10.2 | 10.8 | 18.4 |
| mid_random1 | 8.7 | 18.6 | 20.6 | 12.8 | 6.6 | 7.5 | 13.6 |
| mid_random2 | 8.2 | 22.3 | 20.7 | 11.2 | 7.7 | 9.0 | 14.5 |
| mid_random3 | 8.3 | 18.9 | 21.6 | 11.0 | 7.1 | 9.5 | 13.9 |
| mid_small | 5.0 | 9.6 | 8.0 | 5.3 | 4.7 | 5.9 | 6.7 |
| mid_steps1 | 5.4 | 18.1 | 14.7 | 7.9 | 5.2 | 7.3 | 10.9 |
| mid_steps2 | 5.6 | 18.1 | 14.7 | 7.8 | 5.2 | 7.4 | 10.9 |
| high_big | 14.0 | 33.7 | 29.3 | 15.5 | 10.2 | 11.6 | 21.1 |
| high_random1 | 9.2 | 17.9 | 19.9 | 12.8 | 6.6 | 7.4 | 13.3 |
| high_random2 | 8.7 | 21.3 | 21.3 | 11.1 | 7.8 | 9.0 | 14.4 |
| high_random3 | 8.9 | 19.1 | 22.5 | 11.0 | 7.4 | 9.4 | 14.2 |
| high_small | 4.5 | 9.1 | 8.3 | 5.0 | 4.8 | 6.0 | 6.5 |
| high_steps1 | 6.2 | 19.5 | 15.5 | 7.6 | 5.3 | 7.4 | 11.6 |
| high_steps2 | 6.1 | 19.2 | 15.7 | 7.6 | 5.3 | 7.5 | 11.5 |
| side_big | 10.9 | 29.3 | 26.7 | 14.0 | 10.4 | 11.2 | 18.8 |
| side_random1 | 8.6 | 18.8 | 20.6 | 13.1 | 6.7 | 7.4 | 13.7 |
| side_random2 | 8.3 | 22.5 | 20.9 | 11.3 | 7.8 | 9.0 | 14.6 |
| side_random3 | 8.5 | 19.3 | 21.9 | 11.5 | 7.4 | 9.4 | 14.1 |
| side_small | 4.6 | 9.2 | 8.5 | 5.1 | 4.4 | 6.0 | 6.6 |
| side_steps1 | 5.6 | 17.9 | 14.8 | 7.8 | 5.1 | 7.2 | 10.9 |
| side_steps2 | 5.6 | 18.0 | 15.0 | 7.6 | 5.0 | 7.3 | 10.9 |
| mean of 21 logs | 7.7 | 19.4 | 18.5 | 10.1 | 6.7 | 8.2 | 12.9 |
