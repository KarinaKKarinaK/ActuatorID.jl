# SO-101 logs, 2026-12-15

Follower and leader of one SO-101 pair, recorded in one evening; results in
`hardware/results/so101_session_2026-12-15.md`. All CSVs: `t` in seconds, then `command_<joint>` and
`angle_<joint>` in radians relative to the pose of the move. Logs from `log_feetech_arm.py --full`
also carry `speed_`, `load_` (fraction of full drive), `voltage_`, `current_` (A) and, from about
23:50 on, `temperature_` (C) per joint. `--record` logs carry `t_read`.

| Folder | What |
|---|---|
| `manual/` | `actuatorid-calibrate --record` logs and fits per arm (`<arm>_logs/`, `<arm>.toml`), held-out logs cold and warm, elbow approach-and-hold runs |
| `more/` | more held-out logs; `<arm>_heldout_b` is the locked test set, kept out of every fit and design choice |
| `full/` | 15 s random logs at the mid, high and side poses with telemetry and temperature, and a chirp |
| `repeats*/`, `leader_repeats*/`, `drift/` | the same 15 s command repeated, early, late, after cooling to 30 C, and at night |
| `multisine/`, `chirp/` | 60 s multisine and 0.1 to 3 Hz chirp; the commands are in `commands/` |
| `follower_registers/` | P halved, D doubled, dead zone 3; registers restored and read back after each |
| `follower_elbow_warm/`, `leader_elbow/` | elbow approach-and-hold, warm |
| `follower_policy/`, `policy_retest*/` | blinded policy runs: `real_<letter>_<path>.csv`, letters in `key.json` (opened after scoring) |
| `sim2servo/` | first sim2servo runs on the arm: robot configs, `probe` results per joint, excite logs |
| `leader_all_data.toml` | leader fit on all of the leader logs except `more/leader_heldout_b`, source of `library:sts3215-leader` (`hardware/leader_all_data.py`) |
| `temperatures.csv` | servo temperatures at the start and end of each `--record` log |
