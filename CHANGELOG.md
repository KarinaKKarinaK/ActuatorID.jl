# Changelog

## Unreleased

## 0.24.0

Koch support from public data (`library:koch-community`, the community start and prior for Koch Hub datasets, Koch in the Space), a motion check in `actuatorid check`, and a plain-path baseline for the reach policy.

- `actuatorid policy run --weights none` and `policy sim --weights none` run the reference path alone, the baseline to score the policy against.
- `actuatorid check` reports a motion item: per joint, the seconds the follower moved and the range it covered, with a warning under 20 s or 10 deg, where the fit cannot pin that joint.
- `library:koch-community`: per joint and value, the median of plain fits of 40 public Koch v1.1 LeRobot datasets (Dynamixel). The public Koch table counted one arm twice (two datasets with the same data); corrected to 39 arms. On each arm's held-out episode, scored with the other arms only, 42.2 mrad against 56.7 for the stock Menagerie model and 68.3 for no model (`benchmark/koch_library.py`, `benchmark/results/koch-community.md`). No SO-100 entry: an SO-100-only median ties `library:sts3215-community` on SO-100 arms (`benchmark/results/so100_library.md`).
- `calibrate`, `passport` and `drift` with `--hf-dataset --servos dynamixel` (Koch, no `--start`) start at `library:koch-community` with the same prior: on 40 public Koch arms the median held-out error drops from 40.2 mrad (plain fit) to 37.3, below the community values' 42.2; it beats plain on 23 of 40 (`benchmark/koch_prior.py`, `benchmark/results/koch_prior.md`). `benchmark/koch_library.py` now passes the neutral `--start` so its fits stay plain.

## 0.23.0

Feedforward commands (`actuatorid compensate`), a pretrained reach policy (`actuatorid policy`), helpers for any arm and any sim-to-real project (`actuatorid compare`, `--arm model.xml`, `Servos`), Hub datasets fitted from the community values with a prior, and Python and Julia reading logs identically.

- The community start and prior apply to Hub datasets at 90 fps or less (teleoperation, where the benchmark was run); faster Hub data keeps the plain fit and its error bars.
- `actuatorid compare --model --values` replays through `Servos`, so the fitted delay and firmware ramp are in the simulation; before, they were left out and the real arm showed a false 44 ms lag.
- `calibrate --record` checks the port exists before asking to start, and stops cleanly (exit 2) when there is no one to answer; `policy run` and `--record` without pyserial print how to install it instead of a traceback.
- Error bars: a value whose sensitivity is not finite now loses only its own error bar. Before, one NaN set every error bar of the fit to infinite (seen on Linux with the community start).
- `space/`: a Hugging Face Space (Docker, Gradio) that fits a public SO-100/SO-101 dataset or uploaded logs and shows the passport, with Julia installed and compiled in the image; input checks in `space/checks.py`, tested in CI.
- For any sim-to-real project, on any arm: `actuatorid calibrate --arm model.xml` fits an arm from its MJCF (`actuatorid.arms.from_mjcf` writes the description and a neutral start; it reproduces the shipped `koch.toml` exactly); `actuatorid compare real.csv sim.csv` (or `--model`) lines up a real log with a simulated one and flags joint zero, sign and scale errors and the lag; `actuatorid.Servos` applies fitted values, delay, firmware ramp and load-dependent gain to any `MjModel` in a step loop, with a new randomization draw at reset. Tests in `python/test_helpers.py`.

- `compensate` (Julia, Python) and `actuatorid compensate path.csv --values my_arm.toml --out commands.csv`: feedforward commands that make the fitted arm follow a path, correcting for delay, friction, the firmware ramp and the torque limit, by Levenberg-Marquardt through `simulate_arm` with ForwardDiff. In simulation 68.0 to 18.6 mrad over nine paths, 18.9 when played in another day's fit; on the real arm's policy path a tie with the iterative learning control of `hardware/sim_to_real_policy.py` (`benchmark/results/compensate.md`). Not yet played on a real arm. `firmware_ramp` now takes ForwardDiff commands.

- `actuatorid policy`: a pretrained SO-101 reach policy (numpy MLP, 2,470 weights, 10 KB) trained in MuJoCo on `library:sts3215-follower` with its firmware ramp and domain randomization. `policy sim --target high` runs it in MuJoCo; `policy run PORT --target high` is a dry run until `--go`, then uses the recorder's limits and safety stops, a lower Torque_Limit and a capped command step. In simulation on 100 held-out reaches it ends within 10 mrad on 88% (fitted values) and 83% (held-out random values), against 5% and 2% for the reference alone or for a policy trained on the stock model (`benchmark/train_reach.py`, `benchmark/results/reach_policy.md`). Not run on a real arm yet.

- `read_logs` (so `actuatorid calibrate`) keeps a CSV's `t` as written instead of shifting it to start at 0, so Python and Julia's `load_log_matrix` hand the fit the same arrays. The shift (1e-5 s on two of the leader's 26 logs) was enough for the 8-iteration screen to rank the ramp limits differently from a direct Julia fit. Test: `python/test_read_logs.py`.

- `calibrate`, `passport` and `drift` with `--hf-dataset` (Feetech, no `--start`) start at `library:sts3215-community` with a prior toward it, the weight chosen on the last fitted episode: on 60 public arms the median held-out error drops from 23.2 mrad (plain fit) to 21.6, below the community values' 29.1, and it beats both on most arms (43 and 52 of 60). `benchmark/results/teleop_prior.md`. `--record` and log files are unchanged; the public-arm benchmark keeps its plain fit with an explicit neutral `--start`.

- `actuatorid setup` also loads the Python packages calibrate uses (pandas, pyarrow, huggingface_hub, mujoco), whose first import in a new environment took 17 to 20 s: the first `calibrate` after setup now spends 3 s outside the fit instead of 23. `fit_arm` in Python takes `prior`. Timings and where the first run's time goes: `benchmark/results/first_run.md` (`benchmark/first_run.sh`).

## 0.22.0

One `actuatorid` command with clearer output, an opt-in firmware model for Feetech arms, arm passports and drift checks, Koch arms, and a first answer to how long to record.

- `benchmark/sysid_ramp`, blind: `mujoco.sysid` with the ramp limit free finds 40 rad/s² from a start near it (follower test error unchanged, 5.59, 5.46, 4.68) but stays at far starts (15, 24, 133); an outer screen of candidates also picks 40.
- `passport`: when the logs pin none of the fitted values (usual for teleoperation datasets), the table says so in one line and points to `actuatorid calibrate --record PORT`, instead of a "*" on every value.
- `benchmark/data_needed.py`: how much to record and how long the fit takes. The default `--record` routine (about two minutes) is enough on the follower (more than 2 minutes gains under 0.05 mrad); the command takes about 75 s on 3 cores of an M4. Starting from `library:sts3215-community` or the stock model, or 20 iterations, is no better, so defaults stay (`benchmark/results/data_needed.md`).
- Command line: one `actuatorid <command>` entry point (`--help`, `--version`), the `actuatorid-*` scripts kept as aliases; `actuatorid setup` installs Julia and compiles once. Julia setup output goes to `~/.cache/actuatorid/julia-setup.log`, shown as stages with elapsed time (`--verbose` shows it raw); Hugging Face progress bars are off, one line per download; the steps of a fit show their time.
- Fewer flags: `--units` defaults to auto (read from the data), `--out` to the dataset name or `my_arm`, and `--model so101` downloads the official SO-101 model once. `--record` or `--port` without a port lists the serial ports found. Values the logs do not pin are marked; passport prints its comparison with the public arms as one table.
- The Julia package is pinned to a commit (to the release tag at a release) instead of following main.

- `fit_arm` and `fit_acceleration` take `prior` (default 0, off) and `prior_at`: a weak pull toward the start that settles the directions the logs leave flat (kv against damping below the torque limit, a limit never reached, the torque scale of a light joint), where the fitted values otherwise depend on how the package was compiled.

- Koch (Dynamixel) public benchmark: `benchmark/public_arms_dynamixel.py` scores 40 public LeRobot Koch arms against MuJoCo Menagerie's `low_cost_robot_arm` (joint limits off, as most logs rest past them); on the arm joints the median held-out error goes from 47.8 mrad (stock) to 25.3 (own fit), 29.6 with the other arms' median fit. `actuatorid-calibrate --hf-dataset` reads Koch datasets with `--servos dynamixel`, and `--calibration old` maps LeRobot before 0.2's Koch angles to the Menagerie model.

- Command line: aligned tables with units, a closing summary in calibrate and passport, check findings and drift values as tables with ok/warn/fail/drift words; results on stdout, progress and Julia setup on stderr, colour only on a terminal (`NO_COLOR`, `FORCE_COLOR`), `--quiet`, option groups and examples in every `--help`. calibrate also scores `library:sts3215-community` on the log kept out.
- User errors (missing file, bad flags, port not found, firmware file given to export) print `error:` and `hint:` and exit 2 with no traceback; a failed recording on a bad port now exits 2 instead of 1.

- `fit_arm`: a value at a bound (a delay at 0) or one the logs cannot tell apart (kv and damping when the torque limit is never reached) now gets an infinite error bar of its own instead of making every error bar infinite, so `actuatorid-drift` judges the other values again.

- `actuatorid-passport`: one command that fits an arm (or logs, or a Hub dataset) and writes a one-page HTML passport and a TOML summary, comparing each joint with 60 public arms (`benchmark/public_spread.py`, fits in `benchmark/results/public_arms_fits/`); `--share` prints how to contribute the values by pull request. `actuatorid-drift`: compares two fits and prints what moved, with exit code 1 on drift.

- `actuatorid.sim.firmware_controller(model, values)`: run the firmware model in a MuJoCo step loop (plain numpy), matching `simulate_firmware` to 2e-16 rad on independent hinges. `actuatorid-export` now names this and `sim2servo run --firmware` when given a firmware values file.

- Opt-in firmware-emulating model for Feetech STS3215 arms (`fit_firmware`, `simulate_firmware`; `actuatorid-calibrate --actuator firmware [--registers FILE]`): the servo's own 1 kHz integer-count loop with P, D, dead zone, bias and torque limit from the register values, only the motor fitted. 0.2 to 0.8 mrad closer on the locked test logs of every arm and 6.7 to 7.0 against 20.6 mrad after halving P with no refit, one run per setting (`benchmark/results/firmware.md`). No MuJoCo or Isaac Lab export; the default model is unchanged.

## 0.21.0

- `benchmark/community_library.py --discover` leaves out a newly found dataset whose held-out episode is outside the model's joint ranges after calibration detection, as the listed arms were checked by hand.

- Docs: API documentation site (Documenter) with an example for every exported Julia function and every public Python function, a generated Python API page, a docs workflow deploying to GitHub Pages, and Statement of need, Getting help and governance sections in README and CONTRIBUTING.

- `library:sts3215-community` is now the median of 52 public arms, one per Hub user (31 recorded with LeRobot before 0.2, mapped to the model's zeros), instead of 14: leave-one-out on 58 public arms 29.1 mrad against 34.7 for the old entry, better on 51 of 58. `benchmark/community_datasets.txt` records each arm's calibration (old or new) and drops 7 arms outside the model's joint ranges.

- `benchmark/sysid_ramp`: mujoco.sysid given the same firmware ramp comes within 0.1 mrad on the follower (5.50, 5.36, 4.51 against 5.58, 5.47, 4.67; ours closer on 31 of 42 logs, a tie within noise) and 0.4 on the leader's one log; the README's lead over mujoco.sysid is the ramp, not the fitting method.

- `library:sts3215-leader` is now fitted on all of 2026-12-15's leader logs except the locked set (26 logs, `hardware/leader_all_data.py`, source `hardware/logs_2026_12_15/leader_all_data.toml`): 17.6 mrad on the locked held-out logs against 20.0 for the previous entry (`manual/leader.toml`, the `--record` logs only), elbow_flex 39.2 against 46.4; 5 fits on random 70% subsets give 16.7 to 18.0. The follower entry stays: the same procedure scored 5.0 against 4.6.

- Fix: a fit could crash Julia with signal 11 inside `mass_matrix!` when many windows ran in parallel (seen once on dnn1002/so101_cleanup_table_test_20260725_101717 with 5 fits at a time). Two triple products there took a generic LinearAlgebra path that dispatches at run time; grouped, the mass matrix no longer allocates. Results do not change.

- `--calibration auto|old|new` for `actuatorid-calibrate --hf-dataset` and `actuatorid-check`: SO-100/SO-101 datasets recorded with LeRobot before 0.2 (arm stretched out = 0, `main_` joint names) are mapped to the model's zeros (shoulder_lift 90 minus the stored angle, elbow_flex minus 90, wrist_roll plus 2.8 deg; `actuatorid.convention`), by default only when the names and the joint ranges both say so. `benchmark/public_arms.py` now scores 58 arms, 35 of them old-convention: own fit median 23.2 mrad, stock 56.2, community 34.7.

- `benchmark/public_arms.py`: held-out error on 60 public SO-100/SO-101 arms, one per Hub user, 36 of them recorded with LeRobot before 0.2: median 56.2 mrad with stock so101_new_calib.xml, 29.1 with `library:sts3215-community` (leave-one-out), 23.2 with the arm's own fit; the fit beats stock on 56 of 60 (`benchmark/results/public_arms.md`).

- `actuatorid-check`: a plain-Python check of a LeRobot dataset (local or `--hf-dataset`) or CSV logs before fitting. Per joint it reports the units it can prove, leader and follower range gaps, time at a limit, a constant offset, the lag and, with `--model`, samples past the model's joint ranges, each OK, WARN or FAIL; exit code 1 on FAIL. On maeste/record-test2-clean it fails wrist_flex (the command passes the follower by 24 deg).

## 0.20.1

- `hardware/policy_seeds.py`: the tracking policy trained with 10 seeds on three sets of follower values and run in all three models, in simulation (`hardware/results/so101_policy_seeds.md`). Policies trained on the 2026-12-14 mixed fit stay within 5.8 to 8.0 mrad in all three; those trained on the single-session fit vary widely outside their own model.
- `actuatorid-calibrate` notes when the acceleration limit it picks is a near tie: the two limits fitted to the end leave errors within 2% of each other on the fitted logs, so the delays and gains of the joints whose limit differs may change with the pick. On CursedRock17/so101_teleop_vials_rack_real, no limit and 40 rad/s^2 on wrist_flex finish at 73.2 and 73.3 mrad, and 0.19.0 and 0.20.0 picked differently at round-off level, with wrist_flex's delay at 23 and 50 ms. `--acceleration` also takes one limit per joint (`none/none/none/40/none/none`) to rerun with the other, and `fit_arm` returns the finished errors as `finished` (Julia: a fourth value of `fit_acceleration`).
- notebooks/quickstart.ipynb fits a public dataset with `actuatorid-calibrate --hf-dataset ... --compare so101_new_calib.xml` and plots the episode kept out replayed in MuJoCo, stock against fitted; a form takes your own dataset.

## 0.20.0

- `actuatorid-calibrate --compare model.xml` replays the log kept out in MuJoCo with that model as it is (`actuatorid.sim.replay`), so the table has a stock-model column; it notes when the log's angles leave the model's joint ranges, as datasets from LeRobot before 0.2 do.
- `validation/menagerie_plain.py` also scores the file `write_calibrated` writes, delay in MuJoCo's actuator `delay` attribute and none in Python: 6.6 mrad on the follower's held-out logs with `library:sts3215-follower-noramp` (7.3 with the delay in Python), 20.6 on the leader (21.7). The attribute needs MuJoCo 3.5; 3.4 refuses it, documented in docs/USAGE.md.

## 0.19.2

- `library:sts3215-follower-noramp` and `library:sts3215-leader-noramp`: fitted on the same logs with no firmware ramp, for simulators that run a plain MJCF or PD actuator. Swapped into MuJoCo Menagerie's `so101.xml` and run as a Menagerie user loads it, the follower's held-out error goes from 50.8 mrad stock to 19.5 (29.8 with the ramp-fitted values), 7.3 with the fitted delay; the leader from 52.5 to 28.7, 21.7 with delay (`validation/menagerie_plain.py`).

## 0.19.1

- Faster start: the whole-arm fit is compiled when the package is precompiled (PrecompileTools, `src/precompile.jl`), so a new Python process spends about 4 s starting and compiling before `fit_arm` instead of 12 s, and the first install is no slower (48 s against 53 s, within noise). `benchmark/startup.py` keeps Julia's own depot behind the empty one: without it Julia rebuilt its standard library, about 50 s that no user waits for, which made the first run look like 123 s.

## 0.19.0

Fit public datasets with no arm, start an unknown arm from values of 14 public arms, check an arm for drift before a session, and calibrate faster.

- `library:sts3215-community`: the median of fits of 14 public SO-100 and SO-101 LeRobot datasets (apache-2.0), made by `benchmark/community_library.py`. Scored on each arm's held-out episode with the other arms' median, 31.6 mrad against 34.5 for the values of our one follower, better on 12 of 14 arms. The better start for an arm nobody measured.
- `--hf-dataset` refuses datasets whose joint values look like radians (none past 3.2), which neither `--units` covers.
- Faster `actuatorid-calibrate`: standard errors only for the fit kept, the acceleration limits tried side by side, and the per-log refits in parallel at tolerance 1e-6 (34 s to 9.5 s on three leader logs). Fitted values and held-out error unchanged.
- CI also runs Python 3.11 and 3.13, Windows and Linux arm64.
- `library:sts3215-community` is refreshed monthly: `benchmark/community_library.py --discover` finds new public datasets whose units can be proven, leaves out broken fits, and a workflow opens a pull request for review.
- Results docs: every number now comes from a script named next to it (new scripts for the 2026-12-15 session, the ramp check, day-to-day repeatability and the second-day table); claims no script backs were removed.
- `actuatorid-calibrate --hf-dataset user/repo --units degrees|normalized [--episodes ...]` fits an SO-100 or SO-101 LeRobot dataset from the Hugging Face Hub, no arm needed (`actuatorid.hub`). Downloads only `meta/` and the chosen episodes' data files, reads v2.x and v3 layouts, checks `robot_type` and the joint names, and asks for the units, which datasets do not record. `huggingface_hub` joins the `lerobot` extra.
- `actuatorid-calibrate --compare VALUES` also prints, per joint, the % change of every fitted value against VALUES, and marks DRIFT where the change is larger than 2 standard errors of the fit and also above 15% (3 ms for the delay; `actuatorid.drift.compare`, plain Python). In a simulated check, with two noise seeds, both changed values were marked and nothing else; without the floors two unchanged delays were marked too.
- `actuatorid-calibrate --record PORT --quick --compare my_arm.toml --out today`: a drift check before a session, one pose and 50 s of motion (`record.QUICK`), with wider error bars than the full plan. docs/USAGE.md, "Before a session".
- `--arm so100`, `--arm lekiwi` and `--arm koch` pick the shipped arm descriptions (`actuatorid.arms`). `so100.toml` is written from MuJoCo Menagerie `trs_so_arm100` (Apache-2.0) by `validation/so100_arm.py`, with each zero moved to the middle of its range as LeRobot calibrates; not checked on an SO-100. LeKiwi's arm is the SO-101, so `lekiwi` is the SO-101 file.

## 0.18.3

- `actuatorid-calibrate --compare VALUES` also scores a values file or library entry, unfitted, on the log kept out, next to the fit.
- `actuatorid-calibrate` with 3 or more logs to fit on also fits each log alone, from the joint fit's values, and widens `<out>_ranges.toml` to hold the mean -/+ k standard deviations of the per-log values as well as the error bars (`ranges.from_logs`; `--no-ranges-per-log` skips it). On simulated logs with noise drifting over 0.1 s and values moving 5% from log to log, the ranges held 94% of a new log's values against 76% for the error bars alone (87% against 91% with white noise), at a median 1.3 times the width. The per-log fits took about 12 s next to 4 to 5 s for the joint fit. The file header now says which method made the ranges and what it held in simulation.

## 0.18.2

- `fit_friction` fits the network from 3 random starts (`starts`) and keeps the best. One start could stall in a local minimum on some machines (learned error 1.4 against 1.0 mrad in the test); the best of three reached the noise level everywhere it was run.

## 0.18.1

- `actuatorid-calibrate` also writes `my_arm_genesis.py`, next to the Isaac Lab and mjlab files.

## 0.18.0

Calibrate from a LeRobot setup, use measured values without an arm, export to Genesis, get randomization ranges from every fit, and install faster.

- `actuatorid-calibrate --lerobot-id my_arm [--lerobot-robot so101_follower|so101_leader]` reads the arm's LeRobot calibration JSON (no LeRobot install needed): it sets the servo ids, refuses to record if the limits stored in the servos differ, and fills in `--range-deg` for LeRobot files.
- Values library: `actuatorid.library.get("sts3215", role="follower")`, and `library:sts3215-follower` or `library:sts3215-leader` wherever a values file is taken (`actuatorid-export`, `calibrated_model`), listed by `actuatorid-export library`. Starts from the 2026-12-15 SO-101 follower and leader `--record` fits, for a calibrated model without an arm.
- `actuatorid-calibrate` writes `<out>_ranges.toml` for domain randomization: every fitted value -/+ 2 standard errors (`--ranges-k`, 0 skips it), from the fit's Newey-West error bars; `actuatorid.ranges.load` and `sample` read and draw from it. In simulation 2 standard errors held 88% of the true values (about 60% with noise correlated over 0.1 s), and they cover one session's noise only, so widen them, or use ranges from several fits, for arm-to-arm variation.
- `actuatorid-export genesis values.toml --dt 0.005 --acceleration 40`: a Genesis file with the per-joint setters (kp, kv, force range, damping, frictionloss, armature) and a command filter for the delay, which Genesis lacks. `--acceleration` also adds the firmware ramp, as a small torch `FirmwareRamp`, to the Isaac Lab export. Genesis checked on a six-joint chain in Genesis 1.6.0 (`python/test_genesis.py`, skipped when Genesis is not installed); Isaac Lab checked against its source only.
- `benchmark/startup.py` times a new user's first fit in a fresh venv and Julia depot: about 4 minutes once, almost all of it installing and precompiling Julia packages; later runs spend about 10 s starting Julia and compiling before the fits. Numbers in docs/USAGE.md.
- `import actuatorid` sets `PYTHON_JULIACALL_HANDLE_SIGNALS` before anything can start juliacall; importing juliacall first with several Julia threads crashed the first fit.
- Dropped the OrdinaryDiffEqTsit5 dependency: the adaptive solver is built in (`src/tsit5.jl`) and takes the same steps as Tsit5, so every result is unchanged (`benchmark/solver_compare.py`). A first install is about 50 s shorter (41 s of precompiling instead of 92 s, `benchmark/startup.py`), and a single-joint fit about 1 s faster.

## 0.17.0

Policies train with the fitted firmware ramp, full logs carry servo temperature, and the 2026-12-15 session is in the repo.

- `--record PORT --servos dynamixel` records a Dynamixel X-series arm (Koch v1.1) with the same plan and safety checks, and fits it with the Koch links. Own Protocol 2.0 code over pyserial; each servo's operating mode and firmware profile go to `servos.csv`. Not run on hardware; checked on a simulated bus (`python/test_record_dynamixel.py`).
- `hardware/learned_policy.py` builds its training model with the acceleration ramp the fit found, unless told otherwise (`acceleration=None`). Values without a ramp (mujoco.sysid, stock) are unchanged.
- `--record --telemetry` (Feetech) also logs every servo's speed (rad/s), load (fraction of full drive), voltage, current (A) and temperature (C) each tick, as `speed_<joint>` and so on after `t_read`, from the same sync read (about 0.8 ms more bus time per tick). Off by default: on the leader, logs recorded this way fitted with about twice the elbow damping of plain logs at the same temperature, so the longer read may change what the fit sees. To be checked on hardware before it becomes the default.
- `hardware/log_feetech_arm.py --full` and `hardware/teleoperate.py --full` record each servo's temperature every tick (`temperature_<joint>`, C), from the same sync read, at no extra bus time.
- `hardware/logs_2026_12_15/`: all logs, fits and blinded keys of the 2026-12-15 session, with a README.
- Session 2026-12-15 (`hardware/results/so101_session_2026-12-15.md`): fresh fits 4.2 (follower) and 6.8 mrad (leader), a measured repeatability floor of 2.2 mrad, and a blinded policy test. Train policies on ActuatorID values with the fitted acceleration ramp: without it the policy tracked at 33.4 mrad, with it 8.4 (mujoco.sysid 9.6).
- `--record` logs get a `t_read` column: the time the positions came back, next to `t`, the time the goals were sent. The angles were read 0.3 to 1.1 ms after `t`, and up to 41 ms on a slow read; the new column lets a fit use the true sample time. `t` keeps its meaning, so older logs stay comparable.
- `--record` writes `temperatures.csv`: every servo's temperature at the start and end of each log.
- `--record` replaces the big steps at the high pose with a second random move. Left out of the fit, those steps lowered held-out error on both followers and the leader (0.1 to 0.15 mrad); to be confirmed on new recordings.

## 0.16.0

The leader arm's acceleration limit is now found correctly, and the README leads with a video and the real-arm results.

- `fit_acceleration` finishes the two best candidates, not one. An 8-iteration screen ranked 80 ahead of 40 on the leader arm; fitted to the end, 40 wins and matches the servo registers (held out 9.3 to 9.0 mrad). The follower is unchanged. About 5 to 8 s more per calibration.
- README: a MuJoCo video of one held-out run (real arm, stock model, calibrated model) and a chart of the real-arm head-to-heads first; usage, model, hardware and limits moved to `docs/`.

## 0.15.0

One command calibrates an SO-100 or SO-101: `actuatorid-calibrate --record PORT --out my_arm`.

- Real follower, one command against other tools, in turns in one session on two paths
  (`hardware/results/head_to_head.md`): 4.3 and 4.3 mrad, `mujoco.sysid` on the same logs 6.4
  and 6.3; BAM's published values 4.9 and 5.4, ours in the same rounds 4.3 and 4.0.
- Real leader, the same comparison: 12.5 and 11.6 mrad, `mujoco.sysid` on the same logs 14.7 and 13.3.
- A CMA-ES fit in MuJoCo, the method of PACE, as another baseline (`hardware/compare_cma_es.py`):
  7.4 mrad after 25 minutes on six logs, ours 4.6 on the same logs in under a minute.
- Where the acceleration limit comes from: the servos' registers, which differ between joints on
  one of our arms. The fit had found that from motion alone (`hardware/results/acceleration_registers.md`).
  Correction: 0.14.0 said the Acceleration register is not the cause.
- `--record` stops when a motor reaches 55 °C. The elbow of one arm reached 57 °C after an
  hour of runs, and its error doubled (`hardware/results/so101leader_head_to_head.md`).
- BAM's published values for the STS3215, scored on the real follower (`hardware/compare_bam.py`).
- The fixed-step solvers hold a stuck joint ten times more firmly, as MuJoCo does; before, it
  could creep at up to 0.05 rad/s. Same logs, in MuJoCo, on real control runs in no fit:
  9.3 to 8.8 mrad on the leader, 3.6 to 3.5 on the follower.
- `--record` also makes small moves, three more logs: big ones alone hide friction. On the
  leader, four logs with small moves added to six with big ones: 10.6 to 9.4 mrad on the same runs.
- Fixed: with an acceleration limit, fits reported delays that were too short. The ramped goal
  was held still between samples, half a sample late; it now moves on a straight line. In
  MuJoCo, on held-out logs of the follower: 6.3 to 4.8 mrad for the logs of `--record`, 5.2
  to 4.6 for six older logs, together with the neutral start below (`hardware/results/tool_fits.md`).
- `actuatorid-calibrate` and `actuatorid-lerobot` start from the same neutral servo in every
  joint, not from the values of one SO-101.
- Faster: the fixed-step solvers reuse their buffers (a fit step 1.7 times faster on one
  thread, 2.6 on four, same result), and `fit_acceleration` tries the limits with short fits
  and finishes only the best. The whole choice takes under a minute on six logs.
- `actuatorid-calibrate --record PORT`: records the logs from a Feetech arm (SO-100, SO-101)
  and fits, in one command. The recorder (`actuatorid.record`, `pip install "actuatorid[arm]"`)
  keeps every move inside the servos' stored limits, stops on a joint that is held back, and
  takes the arm home and switches it off. It stops within about 0.3 s when the arm stops
  answering, never starts a move from a guessed position, and sets the servos' acceleration
  to 254 as LeRobot does (`python/test_record.py`).
  First run on a real arm: 4.6 mrad on the log kept out (`hardware/results/so101_one_command.md`).
- Real follower, both tools fitted on the same six logs, two paths: 3.7 and 3.8 mrad for ours,
  7.1 and 6.7 for `mujoco.sysid` (`hardware/results/so101_two_paths.md`).
- An acceleration limit per joint: `fit_acceleration`, `actuatorid-calibrate` and
  `actuatorid-lerobot --acceleration fit` give each joint its own when the servos of an arm
  differ. The choice now runs in Julia (`fit_arm(..., acceleration="fit")` in Python), and
  `FirmwareRamp` takes one limit per joint (`acceleration_limits` reads them from a file).
- Guide: `docs/CALIBRATE.md`, and an issue template to post calibration results.
- README: the real-arm control result split by training logs. On the same two logs ours and
  `mujoco.sysid` tie (5.3 against 5.1 mrad); 3.5 and 3.8 use more logs.
- `hardware/learned_policy.py`: a policy trained with `mujoco.sysid`'s values (simulation only
  so far: 8.6 mrad against 5.5 for ours, in the model closest to the real arm).
- `hardware/sysid_so101.py` fits logs from several poses. Both tools on the same six logs
  (`hardware/compare_6logs.py`): follower 5.2 mrad against 8.0 for `mujoco.sysid`, leader
  10.5 against 11.0.

## 0.14.0

- Real arm: commands designed with the six-log fit track to 3.8 mrad (3 runs), against 5.1
  for `mujoco.sysid` and 16.9 stock. `RUNS` and `SETS` for `hardware/sim_to_real_policy.sh`.
- `actuatorid-calibrate`: one command from recorded logs (LeRobot or CSV) to the values, the
  MuJoCo actuators, Isaac Lab and mjlab configs and a calibrated model, with the acceleration
  limit chosen on the fitted logs and a score on a log kept out. Leader arm: 59.0 to 9.6 mrad.
- Fits on six logs over three poses beat fits on three at one pose, on the same held-out
  logs: follower 7.1 to 4.9 mrad, leader 12.6 to 11.0 (`hardware/more_logs.jl`).
- Second robot: the SO-101 leader arm (21 logs, `hardware/logs_leader/so101leader_*`). On 19
  held-out logs: stock 44.4 mrad, `mujoco.sysid` 17.3, ActuatorID.jl 13.7; the follower's values
  41.4. `hardware/calibrate_leader.jl`, `hardware/compare_leader.py`.
- `fit_acceleration` accepts the logs as any collection.
- Leader control test (`ARM=leader sh hardware/sim_to_real_policy.sh`): a draw, recorded in
  `hardware/results/so101leader_control.md` with both training sets.

- `fit_acceleration` and `actuatorid-lerobot --acceleration fit`: the acceleration limit chosen
  per arm on the fitted logs. 40 rad/s^2 on the SO-101 here, none on all six public datasets
  behind the presets (`hardware/results/presets_acceleration.md`), so the presets are unchanged.
- Drift test (`hardware/drift.sh`, `hardware/results/so101_drift.md`): 12 minutes of motion move
  the error by 0.3 mrad.

- Final real-arm session (`hardware/results/so101_final_session.md`): designed commands
  3.5 mrad with the acceleration limit against 5.1 for the best `mujoco.sysid` variant and 16.9
  stock; a calibrated policy 6.3 against 25.6 stock. Negative results kept: the refit round
  and the designed pan sweep did not help on the real arm.
- `hardware/check_policy.py`: runs a policy in every model of the arm and in perturbed ones,
  and fails it if it tracks worse than no policy or sits at its limit. It flagged both
  policies that oscillated on the real arm and passed the three stable ones.

- **The servos' acceleration limit**: `firmware_ramp` and `acceleration` in
  `simulate_arm`/`fit_arm`, `FirmwareRamp` and `SO101_ACCELERATION` (39 rad/s², measured) in Python.
  Confirmed on a fresh recording in no fit: 7.5 to 4.9 mrad. The servos' Acceleration register
  is not the cause (0 and 254 move the arm within 2.8 mrad).
  In MuJoCo against held-out real logs: hand motion 6.1 to 4.6 mrad, 250 g payload 8.5 to 7.3,
  second-day step moves 9.6 to 9.0 (`hardware/compare_mujoco.py`). New values
  `so101_calibrated_mixed_ramp.toml`, `so101_calibrated_loads_ramp.toml` (and `_stickslip`).
- The real SO-101 repeats a move to 2.9 mrad across days (1.9 to 3.7 per log, `hardware/day_to_day.py`).
- `learned_policy.py lm`: policy training by Levenberg-Marquardt in MuJoCo itself, the
  Jacobian by finite differences of rollouts, MuJoCo's own delay and the ramp included.
  New policies `learned_mujoco_ramp.csv` (2.6 mrad with the ramp) and
  `learned_mujoco_ramp_or_not.csv` (3.0 with, 3.2 without).
- `log_feetech_arm.py` refuses to guess the port when several arms are plugged in, prints
  the servos' Acceleration register and can set it
  (`--acceleration 254`); all arm scripts now pin it. `refit_round.sh` takes the model XML and
  retrains in MuJoCo with the ramp. `sim_to_real_policy.py` gains an `actuatorid_ramp` set.

- `hardware/gradient_policy.jl`: the feedback policy trained by exact gradients through the
  Julia arm model (Levenberg-Marquardt, ForwardDiff), 33 s on a laptop. In MuJoCo it follows
  the targets to 1.7 mrad against 5.5 for random search (4.98 with three times the rounds).
- `gradient_policy.jl` trains on several arms at once, from an earlier policy (`START`),
  on short windows with smoother friction so the search does not stall. A policy trained on
  six public arms fails on this one (34.8 mrad, no policy 32.3); trained on this arm, 2.3.
- Refit rounds: `hardware/refit_round.sh` runs a policy on the arm, refits on those logs
  (`hardware/refit_policy.jl`) and trains it again. In simulation one round took a policy
  from 14.1 to 5.9 mrad on another arm (`hardware/results/so101_refit.md`).
  `learned_policy.py log` stands in for the arm; `score` reads every policy's runs.
- `hardware/design_arm.jl`: predicted error bars of every value for a candidate test move,
  from the exact sensitivities; a 20 s sweep of the shoulder pan
  (`hardware/design/pan_sweep.csv`) should pin its gain about twice as well as the best log.
- `drive_gain` in `simulate_arm`/`fit_arm`: a hobby servo's motor, drive capped and back-EMF on
  top, with the gain read off the logged load (`hardware/drive_gain.py`). On the SO-101 it
  fits worse than one torque limit (`hardware/results/so101_drive.md`).
- README: error bars are the noise of one recording; other fits of the same arm fall 2 to 9
  standard errors away, so randomization ranges come from several fits.

## 0.13.0 (2026-12-12)

- Exports: `actuatorid-export mjlab` writes one mjlab `BuiltinPositionActuatorCfg` per
  joint (delay as mjlab's command lag); `actuatorid-export isaaclab --kind delayed_implicit`
  writes Isaac Lab's `DelayedImplicitActuatorCfg`, PD in the solver as in MuJoCo, with the
  limit as `joint_effort_limit`; `--kind bam` writes Isaac Lab's `BamActuatorCfg`, an
  equivalent DC motor (kt, R and error gain solved from kp, kv and the torque limit).
- `hardware/learned_policy.py arms`: a policy trained on one arm, and one trained on the
  six preset arms, run on every arm (`hardware/results/so101_learned_policy_arms.md`).
- Fixes: `export.set_values` no longer leaves an old MuJoCo delay in place when a drawn
  delay is too long for the buffer (the two stacked). `actuatorid-lerobot --units degrees`
  scales the gripper as LeRobot stores it, 0 to 100 over its range, even with
  `use_degrees`. `DelayedCommands` rounds the delay up to whole steps, as MuJoCo does, and
  takes an empty list. The `--model` message no longer says MuJoCo has no delay.
- Docs: the Isaac Lab export uses Isaac Lab 3.x field names (2.x calls the effort limit
  `effort_limit` and has no friction torque); the docs said 2.x. `mujoco.sysid` also
  gives error bars, which the README listed as a difference.
- The command delay now goes into MuJoCo as its own actuator `delay` (MuJoCo 3.5 and
  newer): `apply_values`, `calibrated_model`, `write_calibrated`, `export.set_values` and
  Julia's `mujoco_xml` (new `timestep` keyword) write `delay` and `nsample`. The earlier
  docs said MuJoCo has no actuator delay; that was out of date. On older MuJoCo the
  delays still come back for `DelayedCommands`. New `actuatorid.sim.prime` fills the
  delay buffers after a reset, without which the arm is driven toward zero for the length
  of the delay (0.3 mrad worse on the real logs; primed, within 0.04 mrad of the delay
  applied by hand).
- MJX (MuJoCo on the GPU, 3.10) accepts `delay` but ignores it: `native_delay=False` on
  `apply_values`, `calibrated_model` and `write_calibrated` keeps the delay out of the model
  and returns it for `DelayedCommands`.
- `mujoco.sysid` fitting its own delay: `hardware/sysid_so101.py ... fit` uses its
  `SignalTransform` delay on the predicted angles. The docs said it cannot fit a delay;
  it can, and the comparison tables now have that column.
- `hardware/learned_policy.py`: a small feedback policy trained in MuJoCo (random
  search, linear per joint) in the official and the calibrated model, scored in every
  model and, through `hardware/log_feetech_arm.py --signal policy:PATH:SEED`, on the real arm.

## 0.12.0 (2026-12-12)

- The 189 real SO-101 logs and fitted values as a Hugging Face dataset:
  `karinakk/so101-actuator-logs`.
- Presets: values of five other SO-101s and one SO-100, fitted on their public LeRobot
  datasets (`hardware/presets.sh`, `hardware/results/presets.md`). Load one by name:
  `calibrated_model(xml, "so101_rebeldot")`; `actuatorid.sim.presets()` lists them. Two
  SO-100 fits and a Koch fit are reported but not shipped: their values are not physical.
- Load-dependent position gain, off by default: `JointServo` has `kp_load`, the gain in use is
  `kp * exp(-kp_load * |gravity torque|)`, fitted only when `free` names it. Python
  `actuatorid.sim.LoadDependentGain` applies it in MuJoCo each step. On the SO-101 fitted with
  250 g logs it cuts the 250 g error from 8.6 to 7.5 mrad and empty step moves from 10.9 to
  9.9 mrad in MuJoCo; it needs payload logs (hardware/results/so101_load_gain.md).
- `actuatorid-export isaaclab`: fitted values as Isaac Lab `DelayedPDActuatorCfg`s, one per
  joint, delay in physics steps. Checked to be valid Python, not run inside Isaac Lab here.
- Domain randomization: `actuatorid.export` makes ranges from several fits (`ranges`),
  draws from them (`sample`) and puts a draw into a compiled MuJoCo model at each reset
  (`set_values`). SO-101 ranges from three fits of the real arm ship with the package.
- `actuatorid-lerobot --check values.toml`: replays new episodes with saved values and flags
  joints whose error grew more than 1.5 times. Fits now store each joint's held-out error.

## 0.11.0 (2026-12-11)

- Python: `actuatorid.sim` uses fitted values in MuJoCo without Julia: `calibrated_model`,
  `write_calibrated`, `DelayedCommands`, `save_values`. Julia now starts only on the first
  fit, so `import actuatorid` is instant. Values of a real SO-101 ship with the package.
- `actuatorid-lerobot --model so101_new_calib.xml` also writes a calibrated copy of the model.
- `notebooks/quickstart.ipynb`, for Colab: measured values in MuJoCo, then a fit of a
  public LeRobot dataset.
- Five public LeRobot datasets from five other people's SO-101s (`hardware/lerobot_community.sh`):
  the fit removes 55 to 88% of the error of no actuator model on an episode kept out.
- `hardware/paired_compare.py`: log-by-log comparison with bootstrap intervals.
- `hardware/sim_to_real_policy.py`: commands designed in MuJoCo with each set of values,
  for playing on the real arm (`--signal file:` in the arm logger). Not run on the arm yet.
- `hardware/replay_mujoco.py` exposes `load_model` and `replay` for the other scripts.

- `solver = :stick_slip` for whole-arm fits: fixed steps with static friction and each
  command held through the step, as MuJoCo takes them. It
  matches BAM's best on BAM's pendulum benchmark (0.44 and 0.49 mrad against 0.47 and
  0.50) in 4.5 s against 58 s on one core. No better than the default on the real arm.
- `hardware/sysid_so101.py` can fit payload logs, so `mujoco.sysid` and ActuatorID.jl
  are compared on the same training logs with a payload: 10.5 against 8.6 mrad.
- README: animated replay of the real arm and a chart against `mujoco.sysid` and BAM
  (`docs/make_figures.py`).

## 0.10.0 (2026-12-11)

- Python: `actuatorid-lerobot file.parquet --out name` goes from the episodes of a LeRobot dataset to the MuJoCo lines of a whole arm in one command, with the SO-101's links and starting values built in (`pip install "actuatorid[lerobot]"`). `fit_arm` takes `window` and `iterations`, `simulate_arm` is new, and Julia now runs on all cores.
- `fit_payload(arm, logs, held, masses)` estimates the mass of a payload nobody weighed: 302 g for an object its owner put at about 250 g.
- `hardware/replay_mujoco.py --payload` places the payload in the jaws. In MuJoCo the values fitted with payload logs are 8.6 mrad off at 250 g, against 15.5 for those fitted on the empty arm and 13.9 for `mujoco.sysid` given our delays.
- Tried and ruled out as the cause of the too stiff gains: link masses that are too heavy. Scaling them to 40, 60 or 80% leaves the same errors.

## 0.9.0 (2026-12-11)

- `with_payload(arm, mass; link, at)` and a log's own `arm` in `fit_arm`: logs with and without a known payload fitted together. On the real SO-101 this takes the error with 250 g in the gripper from 15.7 to 9.3 mrad and teleoperated motion from 7.4 to 6.5, and costs 1.5 mrad on step moves of the empty arm (`hardware/calibrate_so101_loads.jl`).
- Python: `actuatorid.DelayedCommands` applies fitted delays in a simulation that has none.
- `hardware/drive_check.py`: no fitted values, here or from `mujoco.sysid`, predict the drive signal the servos report. Tying the force range to the measured drive gain was tried and doubles the error on step moves, so it is not in the package.
- The leader arm fitted as a whole arm: 10.2 mrad on unseen logs against 52.5 without a model (`hardware/fit_leader_arm.jl`).

- Second day on the real SO-101: 21 whole-arm logs in three poses with telemetry (`hardware/logs_arm`). The calibration of the first day, not refitted, is 8.2 mrad from the real arm on them, the official model 50.1 and the values `mujoco.sysid` fitted to the same data 12.9 (`hardware/second_day.sh`).
- A second set of 21 whole-arm logs with new random moves (`hardware/logs_arm2`) gives the same picture: 8.0 to 8.9 mrad per pose with the calibration of the first day, 13.1 to 13.6 with the `mujoco.sysid` values, 51 to 52 with the official model.
- Stricter head-to-head: `mujoco.sysid` given the delays fitted here before it fits the rest comes to 9.1 mrad on the 42 unseen logs, against 8.2 here and 13.1 without the delays. Most of the difference between the two tools is the delay.
- `fit_arm(...; window = 10.0)` cuts long logs into pieces that start from the measured angles and speed, and all logs and pieces are simulated in parallel. Two step logs and one minute of teleoperation of the real arm fit in 82 s against 158 s, with the same result.
- `simulate_arm` takes `velocities0`.
- Five logs with about 250 g in the gripper (`hardware/logs_payload250`); `hardware/replay_mujoco.py --payload` adds a held mass to the simulation. The simulation is 23 to 35 mrad off on the three joints that carry it, and 19 to 25 with the mass added: the real joints sag more under load than the fitted gains allow.
- Natural motion: on five teleoperated runs in no fit the calibration is 7.4 mrad from the real arm (official model 40.5), or 6.2 with one such run added to the fit; `mujoco.sysid` is at 7.2 to 10.2 depending on its data and on whether it is given our delays (`hardware/natural_motion.sh`).
- `hardware/teleoperate.py` records a follower copying a leader moved by hand; three runs are in `hardware/logs_teleop`. Two short logs with a 66 to 70 g payload are in `hardware/logs_payload`.
- Fixed: a starting guess far from any sensible servo could overflow inside the search and stop the whole fit with an error. The search now takes a smaller step.
- Both loggers take `--stay`, to end in the pose with the motors on, for an arm that does not hold a pose with the motors off (an SO-101 leader). `hardware/campaign_leader.sh` records a leader arm.
- Fixed: the whole-arm logger crashed before logging, from a name used twice. Its telemetry columns and its return to rest after an interrupt are now tested on the arm.

## 0.8.1 (2026-12-11)

- The Python package is published to PyPI on every release: `pip install actuatorid`. The published package uses the Julia code of the same release.

## 0.8.0 (2026-12-11)

- Python: `actuatorid.fit_arm` fits a whole arm and returns the MuJoCo lines; the Python interface is tested in CI.
- The LeRobot converter is tested on a public dataset (`lerobot/svla_so101_pickplace`), takes a range per joint and handles the gripper's scale. `hardware/fit_lerobot.jl` fits its episodes: time constants of 42 to 60 ms on someone else's arm, in line with the arm measured here.
- `validation/error_bars.jl` measures the error bars on thirty simulated joints: the truth is within two standard errors in 89% and within three in 98% of the values.
- The fixed-step integrator takes the slope of friction implicitly.
- Two explanations for the error on loaded joints were tested on the recorded data and ruled out: supply voltage and extra weight at the wrist. No voltage term was added to the model.
- Preparation for a second arm: port selection in all hardware tools, telemetry in the whole-arm logger, `hardware/README.md`, `bin/identify.jl --stiff`.
- Not solved: Kinova Gen3, one xArm7 joint and the Unitree Z1 in simulation.

## 0.7.0 (2026-12-11)

- A calibrated actuator model of the SO-101 for MuJoCo, fitted on whole-arm logs of a real arm (`hardware/calibrate_so101.jl`, values in `hardware/results/so101_calibrated.xml`). Replayed in MuJoCo, moves kept out of the fit are off by 7 mrad instead of the 47 mrad of the official model (`hardware/replay_mujoco.py`, `hardware/sim_to_real.sh`).
- Head-to-head with `mujoco.sysid` on the real logs (`hardware/sysid_so101.py`): 7 mrad against 11 mrad on the unseen moves, 26 s against 70 s.
- A Python interface in `python/`: `actuatorid.fit`, `simulate` and `load_log`, on top of the Julia package through juliacall.

## 0.6.0 (2026-12-11)

- First results on hardware: a real SO-101, all six joints, 91 logs in the repository, fitted and scored on unseen logs by `hardware/fit_so101.jl`. Unseen moves are predicted to 3 to 6 mrad on five of six joints, against 110 to 215 mrad without an actuator model.
- `fit(...; stiff = true)` and `time_constant`: for servos with a stiff controller of their own, where a position log holds the time constant, acceleration, top speed, delay and deadband but not gain and damping. On the real servo this model is 2 to 3 times more accurate than the six motor values.
- `hardware/log_feetech.py` has run on the arm. It can hold the other joints, move slowly to a pose first, return to rest afterwards (also when interrupted), command slow and random moves, and record speed, load, voltage, temperature and current.
- `hardware/log_feetech_arm.py` records all joints moving at once; `hardware/read_registers.py` reads the servos' controller settings.
- Head-to-head with BAM on a simulated pendulum rig (`benchmark/bam_logs.py`, `benchmark/bam_compare.jl`): BAM predicts unseen logs slightly better, ActuatorID.jl fits 8 times faster.
- The table of other arms reports the time constant of a stiff joint, which stays measurable when gain and damping do not. SO-100 friction is recovered with a slow log.
- `validation/mujoco_arm.py` takes `--rate` and `--bits` for the log rate and encoder resolution.
- Known gaps: joints under a gravity load on the real arm (elbow 11 mrad), and the whole arm moving at once (4 to 18 mrad from single-joint models).

## 0.5.0 (2026-12-10)

- `fit` and `fit_arm` take several logs at once. A log of slow moves next to the fast one brings Coulomb friction within 2% on the SO-101 arm (from up to 7%) and within 5% on the Koch arm (from up to 36%).
- `solver = :semi_implicit` on `simulate_arm` and `fit_arm`: fixed steps with velocity terms taken implicitly. One simulation of the SO-101 takes 12 ms instead of 234 ms, and the whole-arm fit with held commands 15 s instead of 245 s. Stiff industrial arms now fit in 30 to 90 seconds.
- The mass matrix uses the composite rigid body algorithm: 0.25 us instead of 1.33 us on the SO-101.
- Error bars account for residuals that stay correlated between samples. They are 4 to 9 times wider on the SO-101 joints, and still too narrow where the model has a small systematic error.
- `benchmark/mujoco_sysid.py`: a head-to-head with MuJoCo's own identification tool on the same log.
- An error bar as large as its value is now reported as not determined.
- Known gap: on the industrial arms the fit reproduces the motion but does not recover the individual motor values.

## 0.4.0 (2026-12-10)

- `hold = true` on `simulate`, `fit`, `fit_arm` and `first_guess`: commands are kept until the next sample, as a servo keeps them. The SO-101 whole-arm fit comes within 0.4% on gain, 1.1% on torque limit and 1.5% on damping, and the round trip through MuJoCo drops to 0.6 to 1.4 mrad. It costs about three times the computing time.
- The arm dynamics are checked against MuJoCo on nine more arms from MuJoCo Menagerie, among them the Franka Panda and FR3, UR5e and KUKA iiwa 14.
- The native explorer describes every parameter, shows the fitted value with its error bar, and plots the difference between model and measurement.
- `validation/README.md` explains the validation data and how to regenerate it.
- Tried and not adopted: a sharper Coulomb friction model, an encoder-aware error measure and a smooth command ramp. None improved the friction estimate; the last one was slower.

## 0.3.0 (2026-12-10)

- Interactive explorers: `explore` writes a page with one slider per parameter; `explore_live` opens the same view as a native window through an optional Makie extension.
- `bin/identify.jl`: from a log to fitted values, reports and MuJoCo and URDF files in one command, with an optional replay in MuJoCo.
- `design_signal` and `information`: search for the most informative test move.
- Load-dependent friction and the servo's motion profile in the joint model.
- A second arm in validation (the Koch low-cost arm) and `first_guess(...; armature)` for arms where gravity is too weak to give the torque scale.
- Faster fits: one joint from one start in 34 ms. Starting points run in parallel.
- The SO-101 test move now stays clear of the joint limits, which brings the gripper in line with the other joints.
- A logger for Dynamixel X-series servos, not yet run on hardware.
- `docs/REFERENCES.md` lists the papers behind each method.

## 0.2.0 (2026-12-10)

- Whole-arm identification: rigid body dynamics (`Arm`, `mass_matrix`, `bias_forces`), `simulate_arm` and `fit_arm`, with results in physical units and an optional shared rotor inertia.
- Learned friction: `fit_friction` adds a small neural network of joint speed to the equation of motion.
- Controller deadband and gear backlash in the joint model.
- Export: `mujoco_xml`, `urdf_xml`, `save_servos`, `load_servos`.
- Fits now use Levenberg-Marquardt with exact Jacobians. One joint from one start takes 62 ms instead of 1.6 s; Optim.jl is no longer a dependency.
- Validation uses the official SO-101 model from TheRobotStudio, in two gain settings, and includes a round trip through MuJoCo.
- A JAX version of the benchmark and a converter for LeRobot dataset episodes.
- Error bars no longer turn `Inf` for every value when one of them sits at zero.

## 0.1.0 (2026-12-10)

First release.

- Joint model with motor gains, torque limit, viscous and Coulomb friction, command delay and gravity load.
- `fit` with exact gradients through the ODE solver, several starting points and standard errors.
- `report` writes a self-contained HTML page of a fit; `bin/fit_log.jl` runs a fit from the command line.
- `drift` compares two fits of the same joint.
- CSV logs, a test signal and synthetic logs with known parameters.
- Validation against the SO-101 model in MuJoCo at 100 and 500 Hz.
- A serial logger for Feetech STS servos, not yet run on hardware.
