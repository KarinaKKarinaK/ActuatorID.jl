# Load-dependent position gain on the SO-101

Question: does a gain that falls with the gravity torque, `kp * exp(-kp_load * |gravity torque|)`,
let one set of values cover the empty arm and the arm holding 250 g?

    julia --project -t 4 hardware/calibrate_so101_load_gain.jl     # prints the first section below

Same five training logs (two step logs and one teleoperation run of the empty arm, two
logs with 250 g) and the same held-out logs as [so101_loads.md](so101_loads.md). Every fit
starts from `so101_calibrated.toml`. The first two rows of each test reproduce
so101_loads.md exactly. Fit times are long because the machine was shared with other
jobs (load average above 100 on 10 cores); the plain fit took 38 s on its own.

## Simulator of this package (`solver = :semi_implicit`)

Load-dependent position gain on the SO-101 (hardware/calibrate_so101_load_gain.jl).
- fitted with payload logs, one gain: 148 s, converged
- fitted with payload logs, kp_load free: 223 s, converged
- fitted on the empty arm (3 logs), kp_load free: 5152 s, converged

Errors in mrad RMS against the real arm, on logs in no fit.

| Test | Values | shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | five joints |
|---|---|---|---|---|---|---|---|
| 250 g payload, 3 logs | fitted on the empty arm (so101_calibrated.toml) | 6.1 | 16.3 | 21.5 | 21.2 | 3.8 | 15.7 |
| 250 g payload, 3 logs | fitted with payload logs, one gain | 5.2 | 10.1 | 12.8 | 11.4 | 3.8 | 9.3 |
| 250 g payload, 3 logs | fitted with payload logs, kp_load free | 5.2 | 9.2 | 11.0 | 9.8 | 3.7 | 8.3 |
| 250 g payload, 3 logs | fitted on the empty arm (3 logs), kp_load free | 5.2 | 20.9 | 90.6 | 20.0 | 3.7 | 42.6 |
| 66 to 70 g payload, 2 logs | fitted on the empty arm (so101_calibrated.toml) | 5.5 | 9.9 | 11.5 | 9.0 | 4.3 | 8.5 |
| 66 to 70 g payload, 2 logs | fitted with payload logs, one gain | 5.2 | 8.0 | 9.7 | 8.4 | 4.2 | 7.4 |
| 66 to 70 g payload, 2 logs | fitted with payload logs, kp_load free | 5.1 | 8.2 | 9.9 | 8.3 | 4.1 | 7.5 |
| 66 to 70 g payload, 2 logs | fitted on the empty arm (3 logs), kp_load free | 5.2 | 8.4 | 12.7 | 9.7 | 4.4 | 8.6 |
| empty, step moves, 40 logs | fitted on the empty arm (so101_calibrated.toml) | 6.2 | 9.9 | 13.0 | 8.3 | 4.5 | 8.9 |
| empty, step moves, 40 logs | fitted with payload logs, one gain | 5.6 | 12.2 | 15.0 | 10.9 | 4.5 | 10.4 |
| empty, step moves, 40 logs | fitted with payload logs, kp_load free | 5.4 | 9.8 | 14.8 | 9.9 | 4.6 | 9.6 |
| empty, step moves, 40 logs | fitted on the empty arm (3 logs), kp_load free | 5.4 | 9.8 | 13.0 | 11.1 | 4.5 | 9.4 |
| empty, teleoperation, 5 runs | fitted on the empty arm (so101_calibrated.toml) | 5.6 | 5.9 | 5.6 | 10.4 | 8.2 | 7.4 |
| empty, teleoperation, 5 runs | fitted with payload logs, one gain | 5.3 | 5.3 | 4.6 | 8.9 | 7.3 | 6.5 |
| empty, teleoperation, 5 runs | fitted with payload logs, kp_load free | 5.1 | 5.7 | 5.0 | 9.1 | 7.2 | 6.6 |
| empty, teleoperation, 5 runs | fitted on the empty arm (3 logs), kp_load free | 5.3 | 5.3 | 4.7 | 9.1 | 7.0 | 6.5 |

fitted with payload logs, kp_load free:

| Joint | kp | kp_load, 1/(N m) | ± | kv | damping | frictionloss | forcerange | delay, ms | armature |
|---|---|---|---|---|---|---|---|---|---|
| shoulder_pan | 343.7 | 0.149 | Inf | 19.28 | 0.008 | 0.261 | 1.03 | 27.9 | 0.0347 |
| shoulder_lift | 68.1 | 1.297 | 0.286 | 1.33 | 0.486 | 0.000 | 2.17 | 32.5 | 0.0347 |
| elbow_flex | 41.7 | 0.381 | 0.082 | 1.12 | 0.172 | 0.474 | 2.17 | 15.5 | 0.0347 |
| wrist_flex | 23.5 | 0.770 | 0.189 | 1.21 | 0.261 | 0.269 | 1.15 | 3.4 | 0.0347 |
| wrist_roll | 340.1 | 11.186 | Inf | 20.16 | 0.000 | 0.248 | 0.86 | 18.1 | 0.0347 |
| gripper | 278.3 | -9.130 | Inf | 18.40 | 0.000 | 0.188 | 0.82 | 19.8 | 0.0347 |

fitted on the empty arm (3 logs), kp_load free:

| Joint | kp | kp_load, 1/(N m) | ± | kv | damping | frictionloss | forcerange | delay, ms | armature |
|---|---|---|---|---|---|---|---|---|---|
| shoulder_pan | 122.8 | -0.175 | Inf | 6.80 | 0.024 | 0.225 | 0.87 | 26.8 | 0.0276 |
| shoulder_lift | 64.4 | 1.999 | 1.479 | 0.70 | 0.567 | 0.000 | 2.18 | 37.2 | 0.0276 |
| elbow_flex | 80.0 | 2.015 | Inf | 0.63 | 0.517 | 0.134 | 2.19 | 25.0 | 0.0276 |
| wrist_flex | 18.5 | 1.268 | Inf | 0.94 | 0.274 | 0.127 | 0.92 | 0.6 | 0.0276 |
| wrist_roll | 172.3 | 15.729 | Inf | 10.00 | 0.000 | 0.201 | 0.71 | 20.3 | 0.0276 |
| gripper | 121.0 | -11.109 | Inf | 7.96 | 0.000 | 0.162 | 0.66 | 19.4 | 0.0276 |

## In MuJoCo, where users run it

    python hardware/replay_mujoco_load_gain.py so101_new_calib.xml hardware/results/so101_calibrated_loads.toml hardware/results/so101_calibrated_load_gain.toml

`so101_calibrated_load_gain.toml` holds the values of the "fitted with payload logs, kp_load
free" fit above. The run below used this file as it is (rerun on the exact values gave the
same numbers as one on the rounded table values); the first row matches the 8.6 mrad of so101_loads.md. Mean mrad RMS over the five joints that
move, payload placed in the model; the empty steps are the 12 logs of `logs_arm2` (steps1,
steps2, big, random4 in each pose).

| Values | 250 g, 3 logs | 66 to 70 g, 2 logs | empty steps, 12 logs |
|---|---|---|---|
| so101_calibrated_loads.toml (one gain) | 8.6 | 7.4 | 10.9 |
| kp_load values, fixed gain (no helper) | 13.1 | 8.4 | 10.3 |
| kp_load values + `LoadDependentGain` | 7.5 | 7.5 | 9.9 |

## What this says

- With payload logs in the fit, the load-dependent gain helps the two sets where one gain
  was worst: 250 g by 1.0 mrad (Julia) and 1.1 mrad (MuJoCo), empty step moves by 0.8 and
  1.0 mrad. On 66 to 70 g and teleoperation it changes 0.1 mrad, which is noise.
- It still does not reach the empty-arm values on empty step moves (8.9).
- It has to be applied every step. With the fitted values but a fixed gain, MuJoCo is far
  worse on 250 g (13.1 against 8.6).
- It cannot be learned from empty-arm logs alone: fitted on them it predicts 250 g at
  42.6 mrad. The logs need a payload.
- `kp_load` is pinned only on the three joints gravity loads (shoulder_lift 1.30 ± 0.29,
  elbow_flex 0.38 ± 0.08, wrist_flex 0.77 ± 0.19 per N m). On shoulder_pan, wrist_roll and
  gripper it has no error bar (Inf) and its value means nothing; it barely acts there because
  their gravity torque is near zero.
- Some other values moved with it (shoulder_lift delay 23.2 to 32.5 ms, wrist_flex 8.7 to
  3.4 ms), so read single values with care.
