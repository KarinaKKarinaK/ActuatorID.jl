The servo firmware's acceleration ramp (39.0 rad/s^2, LeRobot's setting) on the SO-101 (`hardware/calibrate_so101_ramp.jl`).
- empty arm (3 logs), no ramp: 84 s, converged, error left 5.3 mrad
- empty arm (3 logs), ramp: 81 s, converged, error left 2.8 mrad
- with payload logs, no ramp: 114 s, converged, error left 6.5 mrad
- with payload logs, ramp: 86 s, converged, error left 5.0 mrad

Errors in mrad RMS against the real arm, on logs in no fit (simulator of this package, solver = :stick_slip).

| Test | Fitted on | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | five joints |
|---|---|---|---|---|---|---|---|
| 250 g payload, 3 logs | empty arm (3 logs), no ramp | 4.2 | 13.6 | 16.6 | 12.4 | 3.3 | 11.4 |
| 250 g payload, 3 logs | empty arm (3 logs), ramp | 4.3 | 11.3 | 14.8 | 12.2 | 1.9 | 10.2 |
| 250 g payload, 3 logs | with payload logs, no ramp | 4.3 | 10.2 | 13.6 | 11.6 | 3.1 | 9.5 |
| 250 g payload, 3 logs | with payload logs, ramp | 4.2 | 9.6 | 12.5 | 11.0 | 1.8 | 8.8 |
| 66 to 70 g payload, 2 logs | empty arm (3 logs), no ramp | 5.2 | 9.1 | 9.7 | 7.6 | 4.3 | 7.5 |
| 66 to 70 g payload, 2 logs | empty arm (3 logs), ramp | 4.1 | 8.1 | 7.0 | 5.4 | 2.3 | 5.8 |
| 66 to 70 g payload, 2 logs | with payload logs, no ramp | 5.2 | 8.1 | 9.2 | 8.0 | 3.9 | 7.2 |
| 66 to 70 g payload, 2 logs | with payload logs, ramp | 4.2 | 6.8 | 6.1 | 5.4 | 2.1 | 5.2 |
| empty, step moves, 40 logs | empty arm (3 logs), no ramp | 5.0 | 10.6 | 14.2 | 9.4 | 4.3 | 9.4 |
| empty, step moves, 40 logs | empty arm (3 logs), ramp | 3.8 | 9.6 | 6.5 | 4.1 | 2.2 | 5.8 |
| empty, step moves, 40 logs | with payload logs, no ramp | 5.2 | 11.9 | 14.3 | 11.0 | 4.2 | 10.1 |
| empty, step moves, 40 logs | with payload logs, ramp | 3.9 | 9.6 | 6.9 | 4.6 | 2.0 | 6.0 |
| empty, teleoperation, 5 runs | empty arm (3 logs), no ramp | 5.0 | 4.9 | 4.2 | 6.2 | 7.2 | 5.6 |
| empty, teleoperation, 5 runs | empty arm (3 logs), ramp | 3.0 | 4.3 | 4.0 | 3.4 | 2.1 | 3.5 |
| empty, teleoperation, 5 runs | with payload logs, no ramp | 5.0 | 5.7 | 4.1 | 6.4 | 7.3 | 5.8 |
| empty, teleoperation, 5 runs | with payload logs, ramp | 3.1 | 4.9 | 4.2 | 3.5 | 2.0 | 3.7 |
