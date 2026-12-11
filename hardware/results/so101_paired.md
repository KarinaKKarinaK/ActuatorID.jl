Paired comparison on logs in no fit, all joints, mrad RMS (`hardware/paired_compare.py`).
Difference is the other set minus ours: above zero means ours is closer to the real arm.

### Step moves, 42 logs of the second day

| Ours | Other | Ours, mean | Other, mean | Difference | 95% interval | Logs where ours is closer |
|---|---|---|---|---|---|---|
| ActuatorID.jl, step logs | mujoco.sysid, step logs | 8.2 | 13.1 | +4.85 | +4.16 to +5.54 | 42 of 42 |
| ActuatorID.jl, step logs | mujoco.sysid given our delays, step logs | 8.2 | 9.1 | +0.81 | +0.54 to +1.09 | 35 of 42 |
| ActuatorID.jl, mixed | mujoco.sysid, mixed | 8.6 | 12.8 | +4.27 | +3.67 to +4.90 | 42 of 42 |
| ActuatorID.jl, mixed | mujoco.sysid given our delays, mixed | 8.6 | 11.5 | +2.96 | +2.33 to +3.66 | 42 of 42 |
| ActuatorID.jl, mixed | mujoco.sysid given our delays, step logs | 8.6 | 9.1 | +0.50 | +0.22 to +0.81 | 25 of 42 |

### Teleoperation, runs 2 to 6

| Ours | Other | Ours, mean | Other, mean | Difference | 95% interval | Logs where ours is closer |
|---|---|---|---|---|---|---|
| ActuatorID.jl, step logs | mujoco.sysid, step logs | 7.4 | 9.4 | +1.98 | -0.06 to +5.04 | 4 of 5 |
| ActuatorID.jl, step logs | mujoco.sysid given our delays, step logs | 7.4 | 7.2 | -0.20 | -0.30 to -0.12 | 0 of 5 |
| ActuatorID.jl, mixed | mujoco.sysid, mixed | 6.2 | 8.0 | +1.78 | +0.94 to +2.92 | 5 of 5 |
| ActuatorID.jl, mixed | mujoco.sysid given our delays, mixed | 6.2 | 10.2 | +3.94 | +0.98 to +8.30 | 5 of 5 |
| ActuatorID.jl, mixed | mujoco.sysid given our delays, step logs | 6.2 | 7.2 | +1.00 | +0.74 to +1.18 | 5 of 5 |

