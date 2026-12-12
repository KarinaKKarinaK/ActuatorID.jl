Servo motor model with the drive gain from the logged load (hardware/calibrate_so101_drive.jl).
- torque limit, empty arm: 55 s, converged, error left 6.1 mrad
- servo motor, empty arm: 43 s, converged, error left 13.8 mrad
- torque limit, with payload logs: 50 s, converged, error left 7.1 mrad
- servo motor, with payload logs: 45 s, converged, error left 13.1 mrad

Errors in mrad RMS against the real arm, on logs in no fit.

| Test | Model, fitted on | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | five joints |
|---|---|---|---|---|---|---|---|
| 250 g payload, 3 logs | torque limit, empty arm | 5.2 | 14.2 | 18.3 | 13.6 | 3.8 | 12.4 |
| 250 g payload, 3 logs | servo motor, empty arm | 8.3 | 11.5 | 16.9 | 14.9 | 7.2 | 12.3 |
| 250 g payload, 3 logs | torque limit, with payload logs | 5.2 | 10.1 | 12.8 | 11.4 | 3.8 | 9.3 |
| 250 g payload, 3 logs | servo motor, with payload logs | 8.4 | 11.1 | 14.5 | 13.4 | 7.2 | 11.3 |
| 66 to 70 g payload, 2 logs | torque limit, empty arm | 5.2 | 9.4 | 10.6 | 8.5 | 4.4 | 8.0 |
| 66 to 70 g payload, 2 logs | servo motor, empty arm | 12.6 | 15.1 | 15.3 | 13.6 | 13.1 | 14.0 |
| 66 to 70 g payload, 2 logs | torque limit, with payload logs | 5.2 | 8.0 | 9.7 | 8.4 | 4.2 | 7.4 |
| 66 to 70 g payload, 2 logs | servo motor, with payload logs | 12.5 | 15.1 | 15.8 | 13.3 | 13.0 | 14.0 |
| empty, step moves, 40 logs | torque limit, empty arm | 5.4 | 10.4 | 12.7 | 10.6 | 4.5 | 9.3 |
| empty, step moves, 40 logs | servo motor, empty arm | 23.1 | 22.3 | 25.2 | 22.1 | 21.3 | 22.8 |
| empty, step moves, 40 logs | torque limit, with payload logs | 5.6 | 12.2 | 15.0 | 10.9 | 4.5 | 10.4 |
| empty, step moves, 40 logs | servo motor, with payload logs | 23.4 | 21.7 | 25.1 | 22.2 | 21.6 | 22.8 |
| empty, teleoperation, 5 runs | torque limit, empty arm | 5.3 | 5.1 | 4.5 | 8.3 | 7.0 | 6.2 |
| empty, teleoperation, 5 runs | servo motor, empty arm | 7.6 | 7.9 | 6.7 | 8.5 | 8.7 | 7.9 |
| empty, teleoperation, 5 runs | torque limit, with payload logs | 5.3 | 5.3 | 4.6 | 8.9 | 7.3 | 6.5 |
| empty, teleoperation, 5 runs | servo motor, with payload logs | 7.4 | 8.7 | 8.1 | 8.9 | 8.0 | 8.2 |

Servo motor, empty arm: the torque at full drive, kp / drive_gain, against the fitted torque limit

| Joint | kp | drive gain, 1/rad | kp / drive gain, N m | torque limit fit, N m | kv |
|---|---|---|---|---|---|
| shoulder_pan | 24.5 | 2.04 | 12.04 | 0.83 | 2.24 |
| shoulder_lift | 30.9 | 3.44 | 8.98 | 2.22 | 0.96 |
| elbow_flex | 29.8 | 3.18 | 9.36 | 2.31 | 1.08 |
| wrist_flex | 15.7 | 1.78 | 8.84 | 0.94 | 1.65 |
| wrist_roll | 16.0 | 1.65 | 9.72 | 0.67 | 1.80 |
| gripper | 19.7 | 1.84 | 10.72 | 0.64 | 2.03 |

**Verdict: the torque limit model stays.** The servo motor model fits the training logs
half as well (13.8 against 6.1 mrad), is 2.5 times further off on unseen step moves, and
ties on the 250 g payload. Its torque at full drive comes out at 9 to 12 N m, several
times what an STS3215 gives, so the logged drive never reaching full (it stays below 0.95
in every log) does not mean the motor is never limited: the cap is elsewhere, most likely
the firmware's current limit (logged currents peak at 2.5 to 3.5 A). One clip on the
whole torque models that better. The drive gain itself is real, about 3.3 per rad at P
setting 32 and 1.8 at 16 (`so101_drive_gain.toml`).
