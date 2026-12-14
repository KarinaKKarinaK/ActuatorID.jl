Real SO-101 leader, 2026-12-14. Commands designed in MuJoCo with each set of values, played in turns in one session,
error to the reference path, mrad RMS. `so101leader_tool_10logs.toml` and `so101leader_sysid_fitdelay_10logs.toml` are fitted on
the same ten logs. `so101leader_record_small.toml` is what `actuatorid-calibrate --record` wrote from its own logs, which
`mujoco.sysid` has not been given: that row does not compare the tools.

| Session | Commands designed with | Runs | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints | without the elbow |
|---|---|---|---|---|---|---|---|---|---|---|
| first path | `mujoco.sysid`, ten logs | 5 | 11.4 | 8.3 | 25.4 | 9.4 | 8.4 | 4.0 | 13.0 | 8.7 |
| first path | ActuatorID.jl, the same ten logs | 5 | 11.7 | 3.9 | 21.9 | 10.4 | 8.0 | 4.4 | 11.7 | 8.3 |
| second path | `mujoco.sysid`, ten logs | 3 | 11.5 | 7.8 | 30.9 | 10.3 | 7.7 | 6.1 | 15.0 | 8.9 |
| second path | ActuatorID.jl, the same ten logs | 3 | 11.4 | 4.6 | 32.1 | 10.3 | 7.3 | 6.5 | 15.2 | 8.4 |
| second path | ActuatorID.jl, its own `--record` | 3 | 10.9 | 5.2 | 24.9 | 6.6 | 7.1 | 3.0 | 12.0 | 7.0 |
| first path, elbow motor hot | `mujoco.sysid`, six of those logs | 3 | 11.1 | 8.6 | 51.7 | 11.3 | 7.9 | 4.0 | 22.6 | 9.0 |
| first path, elbow motor hot | ActuatorID.jl, the same ten logs | 3 | 11.6 | 3.6 | 47.4 | 11.1 | 7.9 | 4.2 | 20.8 | 8.4 |

The ten logs were recorded with the Acceleration register at 0 and the runs played at 254, which is not the same limit on
this arm ([registers](acceleration_registers.md)), for both tools alike. On equal logs ActuatorID.jl is ahead on the first path, in all five rounds, and level on the second. Without the elbow it
is ahead by 4 to 7% in all three sessions. The elbow decides the totals and it is not a property of the fit: its motor
was at 39 °C before these runs and at 57 °C after them, the others at 29, and its mean offset grew from 5 to over 30 mrad.
No fixed set of values follows that. `--record` now stops when a motor reaches 55 °C.
