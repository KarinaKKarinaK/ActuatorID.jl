Final real-arm session on the SO-101 follower, 2026-12-12. Every run pinned the servos' Acceleration register to 254; servos stayed at 28 to 31 C.

## Feedback policies trained in simulation, run on the real arm

| Policy trained in | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| actuatorid (3 runs) | 103.6 | 6.1 | 11.2 | 7.4 | 7.7 | 3.9 | 42.9 |
| actuatorid_mixed (3 runs) | 9.1 | 6.2 | 8.1 | 4.6 | 4.2 | 4.0 | 6.3 |
| gradient_other_six_arms (3 runs) | 187.1 | 468.9 | 263.1 | 187.1 | 131.6 | 146.6 | 257.5 |
| gradient_so101_calibrated_mixed (3 runs) | 4.9 | 5.0 | 5.5 | 157.7 | 13.5 | 120.8 | 81.4 |
| mujoco_ramp (6 runs) | 7.4 | 5.4 | 6.1 | 16.0 | 6.9 | 10.0 | 9.4 |
| mujoco_ramp_or_not (3 runs) | 6.8 | 5.8 | 6.8 | 17.5 | 9.2 | 13.3 | 10.7 |
| none (3 runs) | 26.0 | 17.2 | 30.7 | 23.2 | 28.2 | 26.1 | 25.6 |
| official (3 runs) | 26.1 | 17.2 | 30.7 | 23.3 | 28.4 | 26.1 | 25.6 |
| refit_r1 (3 runs) | 8.4 | 5.6 | 5.5 | 15.4 | 8.4 | 11.9 | 9.8 |

## Commands designed in MuJoCo, played on the real arm

| Commands designed with | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper | all joints |
|---|---|---|---|---|---|---|---|
| plain (3 runs) | 15.6 | 17.3 | 19.2 | 23.4 | 20.9 | 14.0 | 18.7 |
| official (3 runs) | 14.0 | 14.8 | 18.4 | 21.3 | 18.8 | 12.6 | 16.9 |
| mujoco_sysid (3 runs) | 3.2 | 4.8 | 8.9 | 8.2 | 5.4 | 3.7 | 6.1 |
| mujoco_sysid_delays (3 runs) | 4.6 | 3.9 | 7.7 | 5.7 | 4.6 | 2.8 | 5.1 |
| actuatorid (3 runs) | 4.3 | 5.4 | 7.5 | 6.5 | 3.7 | 3.1 | 5.3 |
| actuatorid_mixed (3 runs) | 4.7 | 5.2 | 7.6 | 10.0 | 3.9 | 4.3 | 6.3 |
| actuatorid_ramp (3 runs) | 2.8 | 3.7 | 2.6 | 4.5 | 4.0 | 2.9 | 3.5 |
| actuatorid_6logs (3 runs, added later) | 3.3 | 3.5 | 4.5 | 4.6 | 3.9 | 2.9 | 3.8 |

`actuatorid_6logs` is the fit `actuatorid-calibrate` makes from six logs over three poses
(`hardware/more_logs.jl`), no hand tuning.

## What it shows

- Calibrated against stock: a policy trained in the calibrated model tracks the targets to
  6.3 mrad on the real arm, against 25.6 for the stock model (no policy is the same, 25.6).
- Designed commands: with the servos' acceleration limit in the model they reach 3.5 mrad,
  against 5.1 for the best `mujoco.sysid` variant and 16.9 for the stock model. The same
  values without the limit reach 6.3.
- A policy trained on six other people's arms oscillated on every joint (257.5 mrad), and
  the gradient policy trained without the acceleration limit oscillated on the wrist flex and
  gripper (81.4). `hardware/check_policy.py` flags both before they reach the arm; it passes the
  three stable policies and misses the step-fit policy, whose error comes from the shoulder pan,
  the joint the fits pin down worst.
- The simulation does not rank the good policies: the best on the arm (6.3) was trained
  without the acceleration limit, and the limit-aware ones (9.1, 10.7) looked better in MuJoCo.
- The refit round did not help here (9.4 before, 9.8 after): it started from this arm's own fit.
- The designed pan sweep (`logs_design/so101_mid_pansweep.csv`) did not pin the pan gain:
  added to the mixed fit it sends the gain from 28 to 186 with no usable error bar, and the
  held-out pan error grows from 4.4 to 5.3 mrad. The design's prediction did not hold.
