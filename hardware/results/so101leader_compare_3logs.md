Leader arm, 18 logs in no fit, three poses (`hardware/compare_leader.py`). mrad RMS, five joints.

| Values | step moves | random moves | all |
|---|---|---|---|
| official MuJoCo model | 50.9 | 39.5 | 45.0 |
| mujoco.sysid, own delay | 17.0 | 13.8 | 15.3 |
| the follower's values (ActuatorID, mixed fit) | 36.0 | 45.1 | 41.3 |
| ActuatorID, fitted on the leader | 14.1 | 11.7 | 12.8 |
