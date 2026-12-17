The same step log played again and again on the follower (`hardware/drift.sh`), scored with
`so101_calibrated_mixed_ramp` and the acceleration limit. Error mrad RMS, five joints.

| Run | Minutes since the first run | Error, mrad |
|---|---|---|
| 1 | 0.0 | 5.4 |
| 2 | 0.9 | 5.5 |
| 3 | 1.8 | 5.4 |
| 4 | 2.7 | 5.5 |
| 5 | 3.6 | 5.5 |
| 6 | 4.5 | 5.7 |
| 7 | 5.4 | 5.6 |
| 8 | 6.3 | 5.6 |
| 9 | 7.2 | 5.6 |
| 10 | 8.0 | 5.7 |
| 11 | 8.8 | 5.6 |
| 12 | 9.6 | 5.6 |
| 13 | 10.4 | 5.8 |
| 14 | 11.2 | 5.7 |
| 15 | 12.0 | 5.7 |

Over 12 minutes of motion the error grows by 0.3 mrad, about the scatter between runs: a fit
made on a cold arm still holds after a quarter of an hour of work.

The minutes column is read from the log files' modification times, which a git checkout
does not keep, so a rerun of `hardware/drift.py` on a fresh clone prints 0.0 there. The error
column reproduces.
