Why the leader arm is fitted less closely than the follower. Held-out error per joint, both
tools fitted on the same six logs (`hardware/compare_6logs.py`), mrad RMS:

| | Pan | Shoulder lift | Elbow | Wrist flex | Wrist roll |
|---|---|---|---|---|---|
| Follower, ActuatorID.jl | 4.3 | 6.2 | 5.6 | 5.1 | 4.4 |
| Leader, ActuatorID.jl | 6.4 | 9.2 | 18.1 | 7.6 | 6.4 |
| Leader, `mujoco.sysid` | 6.4 | 12.3 | 18.1 | 7.9 | 4.7 |

The elbow carries most of it, and both tools stop at the same 18.1. What it is not:

| Idea | Test | Result |
|---|---|---|
| Gear play | a dead band on each command, its width chosen on the training logs (`hardware/diagnostics/leader_play.py`) | the fit picks no play for the elbow; 18.1 stays 18.1 |
| Static friction | the stick-slip solver, same six logs (`SOLVER=stick_slip ARMS=leader julia hardware/more_logs.jl`) | 11.3 mrad over all joints against 11.0 without it |
| Torque falling with speed | the hobby-servo motor (`drive_gain` in `fit_arm`), the gain read off the leader's load readings (`hardware/results/so101leader_drive_gain.toml`, R² 0.96 at the elbow); `DRIVE=... ARMS=leader julia hardware/more_logs.jl` | worse: 14.6 mrad over all joints against 11.0 |
| Hysteresis | error at rest after moving up against after moving down (`hardware/diagnostics/leader_hysteresis.py`) | -0.6 and -4.8 mrad on average: no direction dependence |

What the logs do show: the leader's elbow sags about 50 mrad below its command under gravity,
so it works near its torque limit, and it repeats itself from run to run to only 4 to 10 mrad
(the follower: 1 to 2), so part of its error is noise no model predicts. The leader also
cannot hold 50 to 100 g in its gripper. Four motor models, all fitted on the same logs, stop
at the same place, so we report the leader as it is: ActuatorID.jl 10.5 mrad, `mujoco.sysid`
11.0, close to a tie, both 4 times closer than the official model.
