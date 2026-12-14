BAM's published STS3215 values in its own MuJoCo controller, on 26 logs of the follower
(`hardware/compare_bam.py`). Nothing is fitted to this arm. mrad RMS.

| BAM model | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | five joints |
|---|---|---|---|---|---|---|
| m1 | 18.3 | 21.7 | 27.4 | 21.8 | 18.8 | 21.8 |
| m6 | 19.6 | 21.9 | 25.4 | 22.9 | 20.4 | 22.1 |
| m1, with its acceleration profile | 13.5 | 9.9 | 12.5 | 14.9 | 12.5 | 12.8 |
| m6, with its acceleration profile | 11.4 | 8.4 | 9.8 | 12.7 | 10.4 | 10.6 |
