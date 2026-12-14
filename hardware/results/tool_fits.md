What `actuatorid-calibrate` fits (`hardware/tool_fits.jl`), in MuJoCo, on logs in no fit:
26 of the follower, 4 of the leader. mrad RMS.

| Arm | Values | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | five joints |
|---|---|---|---|---|---|---|---|
| follower | official model | 47.6 | 37.5 | 42.7 | 55.8 | 50.6 | 47.3 |
| follower | `mujoco.sysid`, six logs | 5.7 | 9.5 | 10.0 | 8.3 | 5.9 | 8.0 |
| follower | ActuatorID.jl, the same six logs | 3.6 | 5.9 | 5.3 | 4.5 | 2.9 | 4.6 |
| follower | ActuatorID.jl, from `--record` | 4.1 | 5.9 | 5.3 | 5.2 | 2.9 | 4.8 |
| leader | official model | 55.0 | 39.3 | 61.2 | 28.9 | 22.4 | 43.9 |
| leader | `mujoco.sysid`, six logs | 11.0 | 11.9 | 20.2 | 8.0 | 8.3 | 12.7 |
| leader | ActuatorID.jl, the same six logs | 11.5 | 5.7 | 19.4 | 8.7 | 9.3 | 11.9 |
