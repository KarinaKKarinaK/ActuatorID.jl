The same step log played again and again on the follower (`hardware/drift.sh`), scored with
`so101_calibrated_mixed_ramp` and the acceleration limit. Error mrad RMS, five joints.

| Run | Seconds of logged motion before the run | Error, mrad |
|---|---|---|
| 1 | 0 | 5.4 |
| 2 | 10 | 5.5 |
| 3 | 20 | 5.4 |
| 4 | 30 | 5.5 |
| 5 | 40 | 5.5 |
| 6 | 50 | 5.7 |
| 7 | 60 | 5.6 |
| 8 | 70 | 5.6 |
| 9 | 80 | 5.6 |
| 10 | 90 | 5.7 |
| 11 | 100 | 5.6 |
| 12 | 110 | 5.6 |
| 13 | 120 | 5.8 |
| 14 | 130 | 5.7 |
| 15 | 140 | 5.7 |

Over fifteen runs, 150 s of logged motion, the error grows by 0.3 mrad, about the scatter
between runs: a fit made on a cold arm still holds after repeated work.

The logs hold no wall-clock time, so the runs are placed by the motion logged before them; the
pauses between runs (each run also moves to the pose and back) are not counted. An earlier version
of this table read minutes from the files' modification times (0 to 12 minutes), which a git
checkout does not keep.
