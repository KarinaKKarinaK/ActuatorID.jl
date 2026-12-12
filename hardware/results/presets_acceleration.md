The acceleration limit on the public LeRobot datasets behind the presets
(`actuatorid-lerobot ... --acceleration`, same episodes as `hardware/presets.sh`, the last
one kept out). Error on the held-out episode, five joints, mrad RMS.

| Dataset | No model | Fitted, no limit | Fixed 39 rad/s^2 | `--acceleration fit` | Chosen |
|---|---|---|---|---|---|
| rebeldot | 64.2 | 17.8 | 19.9 | 17.8 | none |
| robocolosseum | 90.8 | 14.3 | 17.6 | 14.3 | none |
| decisionfacts | 54.9 | 24.8 | 24.9 | 24.8 | none |
| ilyagusev | 93.4 | 11.6 | 13.1 | 11.6 | none |
| youliangtan | 110.4 | 18.3 | 28.9 | 18.3 | none |
| svla_pickplace | 39.0 | 5.6 | 5.8 | 5.6 | none |

A fixed limit makes every one worse; chosen on the fitted episodes, the limit comes out as
none on all six, so the presets stay as they were. These are teleoperated episodes at 30 Hz,
smooth enough that the limit never binds. On the SO-101 here, from its own step logs,
`fit_acceleration` picks 40 rad/s^2 and the held-out error falls by a third.

The `--acceleration fit` run on robocolosseum crashed twice inside Julia with threads on and
finished with `PYTHON_JULIACALL_THREADS=1`.
