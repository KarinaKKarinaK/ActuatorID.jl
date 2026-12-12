Fits on 3 and on 6 logs, scored on the same held-out logs (`hardware/more_logs.jl`). mrad RMS, five joints.

| Arm | Held-out logs | Fitted on 3 logs | Fitted on 6 logs |
|---|---|---|---|
| follower | 26 | 7.1 | 4.9 |
| leader | 15 | 12.6 | 11.0 |

The six logs add the other two poses and a random move. More varied data helps both arms
(31% and 13%), and it is what `actuatorid-calibrate` records. Values:
`so101_calibrated_6logs_ramp.toml`, `so101leader_calibrated_6logs.toml`.
