Whole-arm step moves of 2026-12-11 replayed in MuJoCo, all joints, mrad RMS, mean over logs
(`hardware/second_day_summary.py`). Step-log fits: two logs of 2026-12-10. Mixed fits: two
logs of 2026-12-11 (logs_arm mid_small and mid_big) and teleoperation run 1.

| Values from | 42 logs | 40 logs, without the two in the mixed fits |
|---|---|---|
| Official model | 50.7 | 50.8 |
| ActuatorID.jl, step logs | 8.2 | 8.3 |
| ActuatorID.jl, mixed | 8.6 | 8.6 |
| mujoco.sysid, step logs | 13.1 | 13.1 |
| mujoco.sysid, step logs, given our delays | 9.1 | 9.1 |
| mujoco.sysid, mixed | 12.8 | 12.9 |
| mujoco.sysid, mixed, given our delays | 11.5 | 11.5 |
| mujoco.sysid, step logs, fitting its own delay | 10.0 | 10.0 |
| mujoco.sysid, mixed, fitting its own delay | 9.1 | 9.1 |
