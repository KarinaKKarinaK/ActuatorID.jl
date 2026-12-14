Commands designed in MuJoCo with each tool's values, played on the real arm in turns in one session, on two
paths. Error to the path, mrad RMS (`hardware/compare_runs.py`). ActuatorID.jl is what `actuatorid-calibrate
--record` wrote, unchanged. `mujoco.sysid` is fitted on the same nine logs, with its own delay. BAM runs in its
own MuJoCo controller with its acceleration profile, and nothing is fitted to the arm.

| Arm | Path | Commands designed with | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints | each round |
|---|---|---|---|---|---|---|---|---|---|---|
| follower | 1 | `mujoco.sysid`, the same `--record` logs | 3.1 | 6.9 | 10.8 | 7.2 | 4.1 | 2.4 | 6.4 | 6.4, 6.6, 6.2 |
| follower | 1 | **ActuatorID.jl** | 3.2 | 5.2 | 5.8 | 5.2 | 2.9 | 2.1 | 4.3 | 4.2, 4.3, 4.4 |
| follower | 2 | `mujoco.sysid`, the same `--record` logs | 3.0 | 5.9 | 11.0 | 6.6 | 3.2 | 4.3 | 6.3 | 6.1, 6.4, 6.3 |
| follower | 2 | **ActuatorID.jl** | 2.9 | 4.3 | 6.5 | 5.5 | 2.1 | 3.0 | 4.3 | 4.3, 4.2, 4.5 |
| follower | 1 | BAM, published values for this servo | 4.7 | 4.7 | 5.0 | 6.1 | 4.9 | 3.5 | 4.9 | 4.8, 4.9, 5.0 |
| follower | 1 | **ActuatorID.jl** | 3.1 | 4.6 | 5.6 | 5.5 | 3.6 | 2.3 | 4.3 | 4.4, 4.3, 4.2 |
| follower | 2 | BAM, published values for this servo | 4.5 | 3.8 | 5.0 | 7.7 | 4.2 | 6.1 | 5.4 | 5.3, 5.4, 5.5 |
| follower | 2 | **ActuatorID.jl** | 3.1 | 3.8 | 6.3 | 4.2 | 1.9 | 3.4 | 4.0 | 3.9, 4.2, 3.9 |
| leader | 1 | `mujoco.sysid`, the same `--record` logs | 10.3 | 7.6 | 29.9 | 13.2 | 7.0 | 4.1 | 14.7 | 14.6, 14.8, 14.7 |
| leader | 1 | **ActuatorID.jl** | 10.9 | 6.1 | 25.7 | 6.9 | 7.6 | 4.4 | 12.5 | 11.9, 12.8, 12.8 |
| leader | 2 | `mujoco.sysid`, the same `--record` logs | 10.8 | 6.8 | 26.5 | 11.9 | 7.3 | 3.3 | 13.3 | 14.1, 13.5, 12.4 |
| leader | 2 | **ActuatorID.jl** | 10.9 | 5.2 | 23.8 | 6.0 | 7.0 | 3.1 | 11.6 | 11.7, 11.8, 11.2 |
