Leader arm, 19 logs in no fit, three poses (`hardware/compare_leader.py`). mrad RMS, five joints.

| Values | step moves | random moves | all |
|---|---|---|---|
| official MuJoCo model | 50.9 | 39.0 | 44.4 |
| mujoco.sysid, own delay | 18.9 | 16.1 | 17.3 |
| the follower's values (ActuatorID, mixed fit) | 36.0 | 44.9 | 41.4 |
| ActuatorID, fitted on the leader | 15.0 | 12.7 | 13.7 |
