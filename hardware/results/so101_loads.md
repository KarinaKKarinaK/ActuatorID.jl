One set of values for the empty and the loaded arm (hardware/calibrate_so101_loads.jl).
Fit of 5 logs: 38 s, converged. Errors in mrad RMS against the real arm, on logs in no fit.

| Test | Values | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | five joints |
|---|---|---|---|---|---|---|---|
| 250 g payload, 3 logs | fitted on the empty arm | 6.1 | 16.3 | 21.5 | 21.2 | 3.8 | 15.7 |
| 250 g payload, 3 logs | fitted with payload logs | 5.2 | 10.1 | 12.8 | 11.4 | 3.8 | 9.3 |
| 66 to 70 g payload, 2 logs | fitted on the empty arm | 5.5 | 9.9 | 11.5 | 9.0 | 4.3 | 8.5 |
| 66 to 70 g payload, 2 logs | fitted with payload logs | 5.2 | 8.0 | 9.7 | 8.4 | 4.2 | 7.4 |
| empty, step moves, 40 logs | fitted on the empty arm | 6.2 | 9.9 | 13.0 | 8.3 | 4.5 | 8.9 |
| empty, step moves, 40 logs | fitted with payload logs | 5.6 | 12.2 | 15.0 | 10.9 | 4.5 | 10.4 |
| empty, teleoperation, 5 runs | fitted on the empty arm | 5.6 | 5.9 | 5.6 | 10.4 | 8.2 | 7.4 |
| empty, teleoperation, 5 runs | fitted with payload logs | 5.3 | 5.3 | 4.6 | 8.9 | 7.3 | 6.5 |

| Joint | kp, empty arm only | kp, with payload logs | kv | damping | frictionloss | forcerange | delay, ms | armature |
|---|---|---|---|---|---|---|---|---|
| shoulder_pan | 56.3 | 62.4 | 3.71 | 0.061 | 0.145 | 0.70 | 21.8 | 0.0228 |
| shoulder_lift | 63.3 | 33.5 | 1.21 | 0.236 | 0.000 | 1.43 | 23.2 | 0.0228 |
| elbow_flex | 42.3 | 29.9 | 0.61 | 0.418 | 0.424 | 2.11 | 19.5 | 0.0228 |
| wrist_flex | 44.5 | 17.4 | 0.88 | 0.240 | 0.255 | 0.98 | 8.7 | 0.0228 |
| wrist_roll | 111.6 | 129.5 | 7.87 | 0.000 | 0.162 | 0.57 | 16.8 | 0.0228 |
| gripper | 94.8 | 102.0 | 6.60 | 0.000 | 0.134 | 0.55 | 19.7 | 0.0228 |

## Like for like with `mujoco.sysid`, in MuJoCo

Both tools fitted on the same five logs (two step logs and one teleoperation run of
the empty arm, two logs with 250 g), with the 250 g placed in the model for the payload
logs, and `mujoco.sysid` given the delays fitted here (`hardware/sysid_so101.py` with a
fifth argument, 445 s). Replayed with `hardware/replay_mujoco.py --payload 0.25` on the
three 250 g logs in no fit, mrad RMS over the five joints that move:

| Values | mid_steps2 | mid_random1 | mid_random2 | mean |
|---|---|---|---|---|
| Official model | 40.8 | 32.8 | 33.4 | 35.7 |
| ActuatorID.jl, fitted on the empty arm | 17.5 | 14.5 | 14.9 | 15.6 |
| `mujoco.sysid` given our delays, fitted on the empty arm | 16.1 | 13.0 | 13.3 | 14.1 |
| ActuatorID.jl, fitted with payload logs | 9.8 | 8.0 | 8.1 | 8.6 |
| `mujoco.sysid` given our delays, fitted with payload logs | 11.3 | 10.2 | 9.9 | 10.5 |

Fitted on the empty arm, `mujoco.sysid`'s values predict the loaded arm better.
