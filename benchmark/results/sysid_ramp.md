# `mujoco.sysid` with the same firmware ramp (2026-12-23)

Does ActuatorID's lead over `mujoco.sysid` on the real SO-101 come from the fitting method or from the servo
firmware's acceleration ramp? Here `mujoco.sysid` gets the same ramp (`actuatorid.FirmwareRamp`, 40 rad/s², the
limit ActuatorID picks on every set) and fits its own delay. Both tools get the same training logs and the same
5 starts, each tool's start is picked on train error only, and every fit is scored by one MuJoCo replay on logs
in no fit. Five joints, gripper left out, mrad RMS.

## Result

| Set | test logs | ActuatorID 0.16 | `mujoco.sysid` + ramp | ours - sysid, per log | 95% interval | ours closer |
|---|---|---|---|---|---|---|
| follower, day 1 fit | 8 | 5.50 | 5.58 | -0.09 | -0.16 to -0.03 | 7 of 8 |
| follower, day 2 fit | 8 | 5.36 | 5.47 | -0.11 | -0.17 to -0.06 | 8 of 8 |
| follower, older 26 logs | 26 | 4.51 | 4.67 | -0.09 | -0.27 to +0.02 | 16 of 26 |
| all follower logs | 42 in 8 clusters | | | -0.09 | -0.20 to -0.02 | 31 of 42 |
| leader | 1 | 9.76 | 10.18 | -0.42 | one log | 1 of 1 |

With the same ramp the gap almost goes away: about 0.1 mrad (2%) on the follower, under the noise of one log
(about 0.15 mrad), so a tie within noise; 0.4 mrad on the leader's single held-out log. Without the ramp the
same scorer gives `mujoco.sysid` 8.06 on the older 26 logs, against 4.67 with it. ActuatorID's edge is finding the
ramp and the delay from motion, not the fitting method.

Caveats:
- Few clusters (one session or one pose block each), so the intervals are rough; the older 26 interval crosses zero.
- The day 1 and day 2 fits are each scored on the other day's 7 logs, so the 42 follower logs hold 14 logs twice
  (scored with different fits).
- `mujoco.sysid` is handed the ramp limit; it does not find it.
- Fits: 38 of the 40 `mujoco.sysid` fits were made with MuJoCo 3.17, 2 (older 26, start 2) with 3.10. Refitting 15 of the starts with 3.10 gave the
  same train error to 0.04 mrad on 26 of 30 fits; the other 4 are starts that train error does not pick. With the
  3.10 fits only the leader changes, to 10.14. Scoring with 3.10 or 3.17 gives the same numbers to 0.01.
- Splits: last log of the recording plan held out (as `actuatorid-calibrate` does), and `hardware/tool_fits.jl`'s
  six fitted logs with 26 held out. Day 2 follower logs are `hardware/logs_record/follower_day2_*.csv`.

## How to rerun

`fits/` holds every fitted values file, so scoring alone takes a few minutes (half the cores, `AID_WORKERS` to change).
`SO101_XML` is the official `so101_new_calib.xml` (SO-ARM100 repository, `Simulation/SO101`).

```
export SO101_XML=path/to/so101_new_calib.xml
python benchmark/sysid_ramp/score.py > tables.md                              # this file's tables
ACTUATORID_JL_PATH=. python benchmark/sysid_ramp/fit_actuatorid.py            # refit ActuatorID (skips files in fits/)
python benchmark/sysid_ramp/fit_sysid.py follower_day1 0                      # one mujoco.sysid fit, sets and starts 0 to 4
```

`fit_sysid.py` needs `mujoco.sysid` with `ParameterDict` (MuJoCo 3.10 has it). Stage A fits the delay on the
predicted angles (`SignalTransform`, as `hardware/sysid_so101.py fit` does), stage B starts from A and uses A's
delays as command delays; the stage with the lower train error is used. A `mujoco.sysid` fit takes minutes to hours per start.

## Tables from `score.py`

Scored in MuJoCo 3.10.0.

## Per set: test error, five joints, mrad RMS pooled over the set's test logs

Start chosen on train error (no test peeking). Spread = test error over the 5 starts, min to max.

| Set | test logs | ActuatorID 0.16 (best-on-train) | ActuatorID spread | sysid + ramp, best-on-train (variant) | sysid + ramp spread (A and B) | sysid B only (command delay) | ours - sysid, mean per log | 95% interval (cluster bootstrap) | logs ours closer |
|---|---|---|---|---|---|---|---|---|---|
| follower_day1 | 8 | 5.50 (start 0) | 5.50 to 6.36 | 5.58 (A, output delay, start 0) | 5.58 to 8.24 | 5.59 | -0.09 | -0.16 to -0.03 | 7 of 8 |
| follower_day2 | 8 | 5.36 (start 2) | 5.36 to 6.29 | 5.47 (B, command delay, start 0) | 5.47 to 7.80 | 5.47 | -0.11 | -0.17 to -0.06 | 8 of 8 |
| leader | 1 | 9.76 (start 0) | 9.76 to 10.11 | 10.18 (A, output delay, start 4) | 10.09 to 11.44 | 10.13 | -0.42 | n/a (one log) | 1 of 1 |
| older26 | 26 | 4.51 (start 3) | 4.51 to 4.59 | 4.67 (B, command delay, start 1) | 4.67 to 5.46 | 4.67 | -0.09 | -0.27 to +0.02 | 16 of 26 |

All follower test logs, 42 logs in 8 clusters: ours - sysid mean -0.09 mrad, 95% interval -0.20 to -0.02, ours closer on 31 of 42.
(Logs that sit in two clusters, day1 and day2 cross-day tests, come from different fits, so each appears once per fit.)

## Scorer check against hardware/results/tool_fits.md (older26 set, repo fits as shipped)

| Fit | here | tool_fits.md |
|---|---|---|
| ref_aid_6logs | 4.54 | 4.6 |
| ref_sys_fitdelay_cmd | 8.06 | 8.0 |
| ref_sys_fitdelay_out | 7.96 | not reported |

## Per test log, five joints, mrad RMS (best-on-train start for each tool)

| Set | Cluster | Log | ActuatorID | sysid + ramp | ours - sysid |
|---|---|---|---|---|---|
| follower_day1 | day1 holdout | follower_mid_random2 | 4.42 | 4.52 | -0.10 |
| follower_day1 | day1 fit on day2 logs | follower_day2_mid_steps | 6.58 | 6.64 | -0.06 |
| follower_day1 | day1 fit on day2 logs | follower_day2_mid_random1 | 4.19 | 4.33 | -0.14 |
| follower_day1 | day1 fit on day2 logs | follower_day2_high_steps | 8.92 | 8.86 | +0.06 |
| follower_day1 | day1 fit on day2 logs | follower_day2_high_random1 | 5.07 | 5.38 | -0.32 |
| follower_day1 | day1 fit on day2 logs | follower_day2_side_steps | 6.19 | 6.21 | -0.02 |
| follower_day1 | day1 fit on day2 logs | follower_day2_side_random1 | 3.94 | 4.04 | -0.11 |
| follower_day1 | day1 fit on day2 logs | follower_day2_mid_random2 | 4.52 | 4.58 | -0.07 |
| follower_day2 | day2 holdout | follower_day2_mid_random2 | 4.58 | 4.65 | -0.07 |
| follower_day2 | day2 fit on day1 logs | follower_mid_steps | 6.06 | 6.16 | -0.09 |
| follower_day2 | day2 fit on day1 logs | follower_mid_random1 | 4.31 | 4.42 | -0.12 |
| follower_day2 | day2 fit on day1 logs | follower_high_steps | 8.06 | 8.08 | -0.02 |
| follower_day2 | day2 fit on day1 logs | follower_high_random1 | 5.16 | 5.49 | -0.33 |
| follower_day2 | day2 fit on day1 logs | follower_side_steps | 7.59 | 7.66 | -0.07 |
| follower_day2 | day2 fit on day1 logs | follower_side_random1 | 4.00 | 4.06 | -0.07 |
| follower_day2 | day2 fit on day1 logs | follower_mid_random2 | 4.52 | 4.60 | -0.08 |
| leader | leader holdout | leader_small_moves_mid_random2 | 9.76 | 10.18 | -0.42 |
| older26 | arm2 mid | so101_mid_big | 6.15 | 5.96 | +0.20 |
| older26 | arm2 mid | so101_mid_random4 | 4.25 | 4.24 | +0.01 |
| older26 | arm2 mid | so101_mid_random5 | 4.48 | 4.49 | -0.01 |
| older26 | arm2 mid | so101_mid_random6 | 4.71 | 4.78 | -0.07 |
| older26 | arm2 mid | so101_mid_small | 3.98 | 3.99 | -0.01 |
| older26 | arm2 mid | so101_mid_steps1 | 4.35 | 4.35 | +0.00 |
| older26 | arm2 mid | so101_mid_steps2 | 4.36 | 4.39 | -0.03 |
| older26 | arm2 high | so101_high_big | 8.34 | 8.24 | +0.10 |
| older26 | arm2 high | so101_high_random4 | 4.79 | 5.04 | -0.25 |
| older26 | arm2 high | so101_high_random5 | 5.15 | 5.28 | -0.13 |
| older26 | arm2 high | so101_high_random6 | 5.77 | 5.72 | +0.05 |
| older26 | arm2 high | so101_high_small | 3.97 | 4.24 | -0.27 |
| older26 | arm2 high | so101_high_steps1 | 6.17 | 6.08 | +0.09 |
| older26 | arm2 high | so101_high_steps2 | 6.04 | 5.96 | +0.08 |
| older26 | arm2 side | so101_side_big | 6.17 | 6.07 | +0.10 |
| older26 | arm2 side | so101_side_random4 | 4.22 | 4.14 | +0.07 |
| older26 | arm2 side | so101_side_random5 | 4.37 | 4.42 | -0.06 |
| older26 | arm2 side | so101_side_random6 | 4.69 | 4.69 | +0.00 |
| older26 | arm2 side | so101_side_small | 3.57 | 3.60 | -0.03 |
| older26 | arm2 side | so101_side_steps1 | 4.28 | 4.39 | -0.11 |
| older26 | arm2 side | so101_side_steps2 | 4.24 | 4.32 | -0.08 |
| older26 | teleop 2-6 | so101_teleop2 | 3.14 | 3.48 | -0.34 |
| older26 | teleop 2-6 | so101_teleop3 | 3.92 | 4.57 | -0.65 |
| older26 | teleop 2-6 | so101_teleop4 | 3.61 | 3.87 | -0.25 |
| older26 | teleop 2-6 | so101_teleop5 | 4.36 | 4.69 | -0.34 |
| older26 | teleop 2-6 | so101_teleop6 | 4.04 | 4.40 | -0.36 |

## Every start, train and test error (pooled), mrad

| Set | Fit | train | test |
|---|---|---|---|
| follower_day1 | aid_follower_day1_s0 | 5.77 | 5.50 |
| follower_day1 | aid_follower_day1_s1 | 6.46 | 6.18 |
| follower_day1 | aid_follower_day1_s2 | 6.61 | 6.28 |
| follower_day1 | aid_follower_day1_s3 | 5.80 | 5.51 |
| follower_day1 | aid_follower_day1_s4 | 6.69 | 6.36 |
| follower_day1 | sys_follower_day1_s0_A | 5.88 | 5.58 |
| follower_day1 | sys_follower_day1_s1_A | 8.59 | 8.22 |
| follower_day1 | sys_follower_day1_s2_A | 5.88 | 5.58 |
| follower_day1 | sys_follower_day1_s3_A | 5.90 | 5.60 |
| follower_day1 | sys_follower_day1_s4_A | 5.89 | 5.59 |
| follower_day1 | sys_follower_day1_s0_B | 5.89 | 5.59 |
| follower_day1 | sys_follower_day1_s1_B | 8.63 | 8.24 |
| follower_day1 | sys_follower_day1_s2_B | 5.90 | 5.59 |
| follower_day1 | sys_follower_day1_s3_B | 5.91 | 5.60 |
| follower_day1 | sys_follower_day1_s4_B | 5.90 | 5.60 |
| follower_day2 | aid_follower_day2_s0 | 5.70 | 5.38 |
| follower_day2 | aid_follower_day2_s1 | 6.35 | 5.96 |
| follower_day2 | aid_follower_day2_s2 | 5.68 | 5.36 |
| follower_day2 | aid_follower_day2_s3 | 5.70 | 5.38 |
| follower_day2 | aid_follower_day2_s4 | 6.83 | 6.29 |
| follower_day2 | sys_follower_day2_s0_A | 5.79 | 5.48 |
| follower_day2 | sys_follower_day2_s1_A | 8.70 | 7.72 |
| follower_day2 | sys_follower_day2_s2_A | 5.79 | 5.48 |
| follower_day2 | sys_follower_day2_s3_A | 5.81 | 5.49 |
| follower_day2 | sys_follower_day2_s4_A | 5.80 | 5.49 |
| follower_day2 | sys_follower_day2_s0_B | 5.78 | 5.47 |
| follower_day2 | sys_follower_day2_s1_B | 8.76 | 7.80 |
| follower_day2 | sys_follower_day2_s2_B | 5.79 | 5.49 |
| follower_day2 | sys_follower_day2_s3_B | 5.80 | 5.47 |
| follower_day2 | sys_follower_day2_s4_B | 5.80 | 5.49 |
| leader | aid_leader_s0 | 9.53 | 9.76 |
| leader | aid_leader_s1 | 10.27 | 10.09 |
| leader | aid_leader_s2 | 10.22 | 10.11 |
| leader | aid_leader_s3 | 9.59 | 9.76 |
| leader | aid_leader_s4 | 9.69 | 9.77 |
| leader | sys_leader_s0_A | 10.68 | 10.19 |
| leader | sys_leader_s1_A | 13.01 | 11.28 |
| leader | sys_leader_s2_A | 10.75 | 10.18 |
| leader | sys_leader_s3_A | 10.82 | 10.28 |
| leader | sys_leader_s4_A | 10.59 | 10.18 |
| leader | sys_leader_s0_B | 10.62 | 10.09 |
| leader | sys_leader_s1_B | 13.12 | 11.44 |
| leader | sys_leader_s2_B | 10.63 | 10.09 |
| leader | sys_leader_s3_B | 10.80 | 10.27 |
| leader | sys_leader_s4_B | 10.61 | 10.13 |
| older26 | aid_older26_s0 | 4.83 | 4.54 |
| older26 | aid_older26_s1 | 4.93 | 4.59 |
| older26 | aid_older26_s2 | 4.84 | 4.52 |
| older26 | aid_older26_s3 | 4.83 | 4.51 |
| older26 | aid_older26_s4 | 4.83 | 4.53 |
| older26 | sys_older26_s0_A | 5.04 | 4.69 |
| older26 | sys_older26_s1_A | 5.03 | 4.69 |
| older26 | sys_older26_s2_A | 5.03 | 4.69 |
| older26 | sys_older26_s3_A | 6.10 | 5.45 |
| older26 | sys_older26_s4_A | 5.04 | 4.68 |
| older26 | sys_older26_s0_B | 5.02 | 4.68 |
| older26 | sys_older26_s1_B | 5.01 | 4.67 |
| older26 | sys_older26_s2_B | 5.02 | 4.68 |
| older26 | sys_older26_s3_B | 6.10 | 5.46 |
| older26 | sys_older26_s4_B | 5.03 | 4.68 |

## Blind: the limit not handed in

`mujoco.sysid` fits the ramp limit itself: the limit is a sysid parameter (log space, bounds 5 to 200 rad/s²), and a
`custom_rollout` applies `FirmwareRamp` with each step's value. Same values, bounds, starts and optimizer as
`fit_sysid.py`. "Shared" is one limit for all joints, "per joint" one each. The outer screen is a full sysid fit at
each of none, 20, 40 and 80, kept by train error. Test error, mrad:

| Set | ActuatorID | sysid fixed 40 | sysid blind, shared (limit found) | sysid blind, per joint | outer screen picks |
|---|---|---|---|---|---|
| follower day 1 | 5.50 | 5.58 | 5.59 (39.7) | 5.63 | 40 (5.58) |
| follower day 2 | 5.36 | 5.47 | 5.46 (40.2) | 5.42 | 40 (5.47) |
| older 26 | 4.51 | 4.67 | 4.68 (39.3) | 5.13 | 40 (4.68) |
| leader (1 log) | 9.76 | 10.18 | 10.83 (54.9) | 10.28 | 40 (10.09) |

- From a start near 40 (31.6, the middle of the bounds) the shared limit lands at 39.3 to 40.2 on every follower
  set, and test error matches the fixed-40 fit to 0.01 mrad. On the leader it stops at 55, 0.65 mrad worse.
- From far starts it does not move: on follower day 1, starts at 23.8, 14.8 and 132.7 ended there after 0 or 1
  iterations ("insufficient reduction"), train error 30, 45 and 7.2 mrad. Error against the limit has one sharp dip
  at 40 (10: 57, 20: 36, 40: 5.9, 60: 11, 200: 22 mrad) that the local step does not cross. Train error still picks
  the good start here.
- Per joint, a few limits run off (115, 96, the 200 bound) and a delay grows to make up for it.
- The outer screen picks 40 on all four sets.

Per-joint fits and most shared fits use start 0 only; follower day 1 shared has all 5 starts.

```
export SO101_XML=path/to/so101_new_calib.xml
python benchmark/sysid_ramp/fit_blind.py follower_day1 0 shared   # MODE shared | joint | fixed:20 | fixed:80 | fixed:none
python benchmark/sysid_ramp/score_blind.py                        # all tables; fits in benchmark/sysid_ramp/fits_blind
```
