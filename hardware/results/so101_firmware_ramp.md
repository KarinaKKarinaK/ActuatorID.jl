The servo firmware's acceleration ramp (39.0 rad/s^2, LeRobot's setting) on the SO-101 (`hardware/calibrate_so101_ramp.jl`).
- empty arm (3 logs), no ramp: 62 s, converged, error left 6.1 mrad
- empty arm (3 logs), ramp: 59 s, converged, error left 4.2 mrad
- with payload logs, no ramp: 46 s, converged, error left 7.1 mrad
- with payload logs, ramp: 100 s, converged, error left 5.5 mrad

Errors in mrad RMS against the real arm, on logs in no fit (simulator of this package, solver = :semi_implicit).

| Test | Fitted on | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | five joints |
|---|---|---|---|---|---|---|---|
| 250 g payload, 3 logs | empty arm (3 logs), no ramp | 5.2 | 14.2 | 18.3 | 13.6 | 3.8 | 12.4 |
| 250 g payload, 3 logs | empty arm (3 logs), ramp | 5.4 | 13.5 | 16.5 | 13.4 | 2.8 | 11.6 |
| 250 g payload, 3 logs | with payload logs, no ramp | 5.2 | 10.1 | 12.8 | 11.4 | 3.8 | 9.3 |
| 250 g payload, 3 logs | with payload logs, ramp | 5.2 | 8.2 | 11.3 | 10.4 | 2.8 | 8.2 |
| 66 to 70 g payload, 2 logs | empty arm (3 logs), no ramp | 5.2 | 9.4 | 10.6 | 8.5 | 4.4 | 8.0 |
| 66 to 70 g payload, 2 logs | empty arm (3 logs), ramp | 4.2 | 12.2 | 7.2 | 6.8 | 2.7 | 7.4 |
| 66 to 70 g payload, 2 logs | with payload logs, no ramp | 5.2 | 8.0 | 9.7 | 8.4 | 4.2 | 7.4 |
| 66 to 70 g payload, 2 logs | with payload logs, ramp | 4.4 | 7.4 | 7.0 | 6.1 | 2.7 | 5.8 |
| empty, step moves, 40 logs | empty arm (3 logs), no ramp | 5.4 | 10.4 | 12.7 | 10.6 | 4.5 | 9.3 |
| empty, step moves, 40 logs | empty arm (3 logs), ramp | 4.4 | 10.6 | 6.2 | 4.8 | 2.6 | 6.3 |
| empty, step moves, 40 logs | with payload logs, no ramp | 5.6 | 12.2 | 15.0 | 10.9 | 4.5 | 10.4 |
| empty, step moves, 40 logs | with payload logs, ramp | 4.4 | 10.1 | 7.4 | 5.6 | 2.6 | 6.5 |
| empty, teleoperation, 5 runs | empty arm (3 logs), no ramp | 5.3 | 5.1 | 4.5 | 8.3 | 7.0 | 6.2 |
| empty, teleoperation, 5 runs | empty arm (3 logs), ramp | 3.7 | 4.3 | 3.7 | 5.6 | 3.2 | 4.2 |
| empty, teleoperation, 5 runs | with payload logs, no ramp | 5.3 | 5.3 | 4.6 | 8.9 | 7.3 | 6.5 |
| empty, teleoperation, 5 runs | with payload logs, ramp | 3.8 | 4.5 | 4.2 | 6.2 | 3.3 | 4.5 |
