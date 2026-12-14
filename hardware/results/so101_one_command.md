First real run of `actuatorid-calibrate --record PORT --out follower` on the SO-101 follower,
2026-12-14: seven logs in three poses, 7,861 samples, no missed reads, then the fit, with no
setting changed. Logs: `hardware/logs_record/follower_*.csv`, values: `so101_one_command.toml`.
"No model" is the distance between the commands and the arm, not the stock model's error.

acceleration limit (rad/s^2: error left on the fitted logs, mrad): none: 8.2, 20.0: 25.4, 40.0: 5.6, 80.0: 6.5 -> 40.0

fitted on 6 log(s); error on the log kept out, mrad RMS

| Joint | No model | Fitted | kp | delay, ms |
|---|---|---|---|---|
| shoulder_pan | 84.2 | 3.9 | 291.7 | 5 |
| shoulder_lift | 71.7 | 5.8 | 22.3 | 2 |
| elbow_flex | 79.6 | 6.1 | 27.1 | 2 |
| wrist_flex | 75.3 | 5.0 | 25.7 | 0 |
| wrist_roll | 88.6 | 3.1 | 430.7 | 0 |
| gripper | 80.7 | 2.6 | 335.0 | 0 |
| all joints | 80.2 | 4.6 | | |
