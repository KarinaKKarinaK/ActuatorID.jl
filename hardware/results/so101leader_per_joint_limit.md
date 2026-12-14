Both tools fitted on the same six leader logs of 2026-12-14 (`hardware/logs_leader2/*_big{steps,random1}.csv`),
scored in MuJoCo on logs in no fit. mrad RMS, five joints. `mujoco.sysid` fits its own delay.

| Held-out logs | Values | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | five joints |
|---|---|---|---|---|---|---|---|
| same day, 4 logs | official model | 55.0 | 39.3 | 61.2 | 28.9 | 22.4 | 43.9 |
| | `mujoco.sysid` | 11.0 | 11.9 | 20.2 | 8.0 | 8.3 | 12.7 |
| | ActuatorID.jl, limit per joint | 11.0 | 5.6 | 19.3 | 8.0 | 13.2 | 12.3 |
| earlier session, 15 logs | official model | 30.3 | 43.6 | 67.6 | 32.0 | 23.1 | 42.3 |
| | `mujoco.sysid` | 34.1 | 14.2 | 24.8 | 8.0 | 5.5 | 20.4 |
| | ActuatorID.jl, limit per joint | 34.2 | 7.0 | 24.7 | 8.0 | 10.3 | 20.0 |

- Overall a tie. `fit_acceleration` gives the shoulder lift a limit (40 rad/s^2) and no other joint; there
  the error is half that of `mujoco.sysid`, on both sets. Our wrist roll is worse, on both sets.
- The elbow is the largest error of both tools.
- The shoulder pan changed between the sessions: a fit of either day misses the other day's pan by 34 to
  39 mrad, with both tools, and its own day's by 6 to 11. Refit an arm after something on it changes.
