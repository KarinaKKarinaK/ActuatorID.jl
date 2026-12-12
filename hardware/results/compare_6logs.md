Both tools fitted on the same six logs over three poses, scored in MuJoCo on the same
held-out logs (`hardware/compare_6logs.py`). mrad RMS, five joints.

| Arm | Held-out logs | Official model | mujoco.sysid, six logs | ActuatorID.jl, six logs |
|---|---|---|---|---|
| follower | 26 | 47.3 | 8.0 | 5.2 |
| leader | 15 | 42.3 | 11.0 | 10.5 |

Given the same six logs, ActuatorID.jl is 35% closer than `mujoco.sysid` on the follower and
5% closer on the leader, close to a tie. Both are 4 to 9 times closer than the official model.
