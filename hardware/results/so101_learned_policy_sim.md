Each policy run in each model on five held-out target sequences of 12 s: error to the targets,
mrad RMS (`hardware/learned_policy.py sim`). The fitted models stand in for the real arm here.

| Policy | run in official | run in actuatorid | run in actuatorid_mixed | run in mujoco_sysid_mixed |
|---|---|---|---|---|
| none (command = target) | 5.5 | 31.2 | 32.3 | 32.2 |
| trained in official | 5.5 | 31.2 | 32.3 | 32.2 |
| trained in actuatorid | 64.6 | 6.3 | 6.9 | 31.2 |
| trained in actuatorid_mixed | 50.3 | 5.8 | 5.5 | 6.0 |
| trained in mujoco_sysid_mixed | 40.6 | 8.1 | 8.6 | 8.4 |
| gradients in Julia, other_six_arms | 21.5 | 22.5 | 34.8 | 57.1 |
| gradients in Julia, so101_calibrated_mixed | 16.7 | 2.1 | 2.3 | 46.4 |

[exited with code 0]

`trained in mujoco_sysid_mixed`: the same training with `mujoco.sysid`'s values, fitted on the
same logs as `actuatorid_mixed`. In simulation only so far; on the real arm, the policy trained
in `actuatorid_mixed` tracks to 6.3 mrad and none to 25.6.
