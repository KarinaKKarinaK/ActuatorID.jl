# Firmware-emulating servo model (opt-in)

`simulate_firmware` / `fit_firmware` in Julia, `actuatorid.fit_firmware` in Python,
`actuatorid-calibrate --actuator firmware` on the command line. Scripts: `benchmark/firmware/`.

## Model

- Controller from the registers, not fitted, at the servo's 1 kHz tick in whole encoder counts:
  error minus the dead zone (regs 26/27), `P * e / 4 + D * de / 8` (regs 21/22, I = 0), with `de` the
  error change refreshed every 10 ticks, plus `16 * sign(out)` (reg 24), clamped at reg 48, after the
  firmware's 39 rad/s² goal ramp (regs 41/85/86).
- Plant, fitted: `clamp(tau * V/7.4 * duty - kemf * speed, ±limit) - damping * speed - Coulomb`, with the
  arm's rigid body dynamics and gravity and one rotor inertia shared by all joints. 6 values per joint
  plus the inertia: the same count as the default model with `tie_armature = true`.
- Gradients through the rounding are straight-through (exact integers forward, identity derivative);
  the bias relay has none.
- Registers built in: those read on our SO-101 follower (`hardware/results/so101_registers.md`; the
  register-change log confirms it is the follower: P 16, 32, 32, 16, 16, 16). The leader is assumed to
  use the same values.
- A variant that also fitted per-joint scales on P, D and bias gave nothing over the register values
  (-0.02 mrad [-0.35, +0.28] across sessions) and is not included.

## Commands

```
julia --project -t 5 benchmark/firmware/fit.jl follower_day2      # 5 starts per model; also follower_day1, leader, old
julia --project -t 5 benchmark/firmware/locked.jl                 # locked test table, from benchmark/firmware/fits
julia --project -t 5 benchmark/firmware/registers.jl              # register-change table
```

All logs are in the repository: `hardware/logs_record` (follower day 1, day 2 and leader sessions),
`hardware/logs_arm`, `logs_arm2`, `logs_teleop` (older follower) and
`hardware/logs_2026_12_15/follower_registers` (register changes). The split is in `common.jl`; it was
written before any modelling. `fit.jl` writes `benchmark/firmware/fits/`; the fits behind the tables
below were made with the research version of this code and are not in the repository.

## Locked test (mrad RMS, test logs looked at once; firmware minus default with 95% interval)

5 starts per model, best on train kept. Within one arm the interval is a 5 s block bootstrap, which is
within-session and so optimistic.

| Arm | Floor | Default | Firmware | Firmware minus default | At reversals: default / firmware, difference |
|---|---|---|---|---|---|
| follower day 2 | 1.1 to 1.6 | 8.93 | 8.11 | -0.81 [-1.49, -0.07] | 10.48 / 9.52, -0.96 [-1.69, -0.07] |
| follower day 1 | 1.1 to 1.6 | 9.30 | 8.68 | -0.62 [-1.11, -0.05] | 11.08 / 10.35, -0.73 [-1.26, -0.04] |
| leader | 3 to 9.6 | 13.75 | 13.12* | -0.63 [-1.37, +0.21]* | 15.27 / 14.47*, -0.80 [-1.55, +0.16]* |
| older follower (23 logs) | 1.1 to 1.6 | 4.31 | 4.14* | -0.17 [-0.28, -0.07]* | 5.00 / 4.79*, -0.21 [-0.39, -0.05]* |

Session-level bootstrap over the 5 recording sessions: -0.48 mrad [-0.78, -0.10]*, at reversals
-0.57 [-0.94, -0.10]*.

The two follower rows are reproduced exactly by `locked.jl` with this code from the research fits.

\* Not the model shipped here. On the leader and the older follower the best of 5 starts was a perturbed
start (4 and 5), and the research code perturbed three controller scales along with the plant values
and then held them fixed, so those fits ran P, D and bias at 0.5 to 2 times the register values. The
shipped model has no such scales. These rows and the session-level figure need `fit.jl leader`,
`fit.jl old` and `locked.jl` rerun. The follower day 1 and day 2 fits came from start 1, with scales
of exactly 1.

## Register changes, no refit (hardware session 2026-12-15, mid pose, 15 s; mrad RMS, all joints / at reversals)

The firmware model is given the new registers; "stock" is the same fit told the old registers. The
default model cannot represent a register change and keeps its fitted gains.

| Fit from | Setting | Default | Firmware | Firmware, stock registers |
|---|---|---|---|---|
| follower day 2 | P halved | 20.65 / 17.89 | 6.96 / 8.04 | 20.29 / 17.60 |
| follower day 2 | D doubled | 6.36 / 6.83 | 5.20 / 5.83 | 6.42 / 7.00 |
| follower day 2 | dead zone 3 | 5.09 / 5.26 | 4.53 / 5.10 | 4.94 / 5.18 |
| follower day 1 | P halved | 20.63 / 18.01 | 6.74 / 7.84 | 20.28 / 17.72 |
| follower day 1 | D doubled | 6.18 / 6.61 | 5.08 / 5.67 | 6.25 / 6.78 |
| follower day 1 | dead zone 3 | 5.07 / 5.27 | 4.47 / 5.02 | 4.90 / 5.16 |

Reproduced exactly by `registers.jl` with this code from the research fits. The research fit of the
older follower (6.29, 5.15 and 4.73 mrad) carries the controller scales described above and is left
out until it is refitted.

## Checks of this code against the research version

- Forward model: on the three register-change logs, `simulate_firmware` with the day 1 and day 2 fits
  matches the research simulation to the last bit (largest difference 0).
- Gradient: ForwardDiff through `simulate_firmware` equals the research version's on a short piece of a train log.
- Fit: `fit_firmware` from start 1 on the older follower's train logs leaves 4.13 mrad on train and
  4.01 on validation; the research fit from the same start left 4.13 and 4.02. 40 s on 5 threads.
- Default path: `fit_arm`, `simulate_arm`, `save_servos`, `mujoco_xml` and `urdf_xml` give
  byte-identical output before and after this change.

## Caveats

- One run per register setting, and no stock-register run from the same session: no interval and no
  floor for the register table.
- The gain on normal logs is small. The follower test logs score about 9 mrad against 3.5 on
  validation: shoulder_lift sits at 17 to 20 mrad on `high_steps` for both models. It is not an offset
  (mean 6 of 29 mrad), sag or a session difference: it sits in the last 2 s, a 2 to 3 Hz sweep at the
  high pose, a move the train logs make only at the mid and side poses. Fitted with the other session's
  `high_steps` added, the default model scores 7.3 and 8.0 mrad on `high_steps` (from 13.8 and 13.1);
  adding a random log instead changes nothing. Both models stay 3 to 8 times above the noise floor.
- Two test logs per arm on three of the four arms.
- The fit is slower than the default model's; in the research runs 1.5 to 3 times on the same logs.
- The D refresh period (10 ticks) was chosen on validation logs; register 81 may set it and was not read.
- No MuJoCo, URDF, Isaac Lab, mjlab or Genesis export: those simulators have no integer-count servo
  loop. `mujoco_xml`, `urdf_xml`, `load_values` and `actuatorid-export` refuse a firmware values file.
- Feetech STS3215 only; the integral term (register 23) is not modelled and must be 0.
