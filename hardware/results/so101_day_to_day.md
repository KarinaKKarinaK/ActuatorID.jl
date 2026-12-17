The same command file on the real follower a day apart (`hardware/day_to_day.py`). Difference
between the recorded angles, mrad RMS, five joints.

| Move | 2026-12-10 against logs_arm | 2026-12-10 against logs_arm2 |
|---|---|---|
| steps1 | 3.7 | 3.7 |
| steps2 | 3.3 | 3.2 |
| big | 2.4 | 2.3 |
| small | 1.9 | 2.2 |

Over all 8 pairs: 2.9 mrad.

The commands are the same files; the moves are timed by the logger, so step edges can fall a
sample apart, which adds to the difference.
