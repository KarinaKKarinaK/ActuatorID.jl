# Recording on a real arm

Tools for Feetech STS servos (SO-100, SO-101). They need `pyserial`; with
[uv](https://docs.astral.sh/uv/) nothing has to be installed:

```sh
uv run --no-project --with pyserial python hardware/read_registers.py 1 2 3 4 5 6
```

## Before anything moves

1. Clear the space around the arm. Keep a hand near the power plug.
2. Read only, nothing moves: `read_registers.py` prints every servo's position, angle
   limits, controller settings and supply voltage. With two arms connected, pass
   `--port` to every command; without it the first port found is used.
3. Note the rest position and the `min angle` and `max angle` of every joint. The
   loggers take them as `--low` and `--high` and refuse a move that would leave them.

## One joint

```sh
python hardware/log_feetech.py --id 5 --out wrist_roll.csv                 # read only
python hardware/log_feetech.py --id 5 --out wrist_roll.csv --move          # 9 degrees either side
python hardware/log_feetech.py --id 2 --centre 1400 --hold 3:2500,1,4,5,6 \
    --low 852 --high 3243 --amplitude 0.3 --full --out lift.csv --move
```

`--hold` keeps the other joints powered so they stay in place and can bring them to a
pose first: raise the elbow before anything else, so the wrist moves in free air.
`--centre` moves the joint slowly to a count before the test. `--signal slow` and
`--signal random:1` give other moves; `--full` adds speed, load, voltage, temperature
and current. Everything returns slowly to where it started and is switched off at
the end, also when interrupted.

## The whole arm

```sh
python hardware/log_feetech_arm.py --pose 3:2500,2:1400,1:2047,4:2047,5:2047,6:2047 \
    --names shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper --out arm.csv --move
```

`--pose` lists the servos in the order they are brought to the pose; they go back in
reverse. Try a new pose with `--amplitude 0.05` first.

## Full sets

`campaign.sh` records six moves on every joint, `campaign_arm.sh` 21 whole-arm moves
in three poses. Both hold counts for one calibrated arm: read your own limits first
and edit them. `PORT`, `PREFIX`, `OUT` and `FULL=--full` are taken from the environment.

## From logs to results

| Script | What it does |
|---|---|
| `fit_so101.jl` | fits every joint and scores the fits on logs kept out |
| `calibrate_so101.jl` | fits the actuators of the official MuJoCo model to whole-arm logs |
| `replay_mujoco.py`, `sim_to_real.sh` | replay the logs in MuJoCo, before and after calibration |
| `sysid_so101.py` | the same calibration with `mujoco.sysid`, for comparison; `fit` as third argument lets it fit a delay too |
| `sim_to_real_policy.py`, `.sh` | commands designed in MuJoCo with each set of values, played on the arm |
| `learned_policy.py`, `.sh` | a feedback policy trained in MuJoCo with each set of values, run closed loop on the arm |
| `gradient_policy.jl` | the same policy trained by exact gradients through the Julia model, for one or several arms |
| `refit_round.sh`, `refit_policy.jl` | run a policy on the arm, refit on those logs, train it again |
| `design_arm.jl` | predicted error bars of every value for a candidate test move; writes `design/pan_sweep.csv` |
| `drive_gain.py`, `calibrate_so101_drive.jl` | the servo drive gain read off the logged load, and a motor model built on it |
| `telemetry_summary.py` | top speed, load, current and voltage the servos reported |

Results of the arm recorded on 2026-12-10 are in `results/`.
