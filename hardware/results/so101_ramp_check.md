Check of the servos' acceleration limit on the real SO-101, recorded after every fit
(`hardware/logs_ramp_check/`). The step log `logs_arm2/so101_mid_steps1` played again on the
follower, once with every servo's Acceleration register at 0 and once at 254. Error in mrad
RMS, five joints, MuJoCo replay with the values of `so101_calibrated_mixed` (no ramp) and
`so101_calibrated_mixed_ramp` (ramp at 39 rad/s^2).

| Run | Against the original recording | No-ramp model | Ramp model |
|---|---|---|---|
| Acceleration register 0 | 3.5 | 7.5 | 4.9 |
| Acceleration register 254 | 3.8 | 7.6 | 5.2 |

The two runs are 2.8 mrad apart, as close as the arm repeats itself, so the register does
not cause the ramp; the servos limit their acceleration either way. The ramp model is
closer at both settings.
