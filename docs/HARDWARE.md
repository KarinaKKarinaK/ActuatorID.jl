# Real arms: tools and tips

Back to the [README](../README.md). Results measured with these tools are in [RESULTS_REAL.md](RESULTS_REAL.md).

The first 189 logs of the real SO-101 and the values fitted from them are also on the Hugging Face
Hub as a dataset: [karinakk/so101-actuator-logs](https://huggingface.co/datasets/karinakk/so101-actuator-logs).

| Tool | What it does | Tested on |
|---|---|---|
| `hardware/log_feetech.py` | records a test move of one Feetech STS servo (SO-100, SO-101), with the other joints held; steps, slow or random moves; optionally speed, load, voltage, temperature and current | a real SO-101, all six joints |
| `hardware/read_registers.py` | reads the servos' controller settings | a real SO-101 |
| `hardware/log_feetech_arm.py` | records all joints moving at once | a real SO-101 |
| `hardware/campaign.sh` | records the full set of moves on every joint | a real SO-101 |
| `hardware/calibrate_so101.jl`, `hardware/replay_mujoco.py` | fit the official MuJoCo model's actuators to whole-arm logs and replay the logs in MuJoCo | logs of a real SO-101 |
| `hardware/teleoperate.py` | records a follower copying a leader moved by hand | a real SO-101 leader and follower |
| `hardware/campaign_arm.sh`, `hardware/campaign_leader.sh` | whole-arm moves in three poses; the single-joint set for a leader arm | a real SO-101 |
| `hardware/calibrate_so101_loads.jl`, `hardware/drive_check.py`, `hardware/fit_leader_arm.jl` | the fit with payload logs, the check against the servos' drive signal, the leader as a whole arm | logs of a real SO-101 |
| `hardware/telemetry_summary.py` | top speed, load, current and voltage the servos reported | a real SO-101 |
| `hardware/log_dynamixel.py` | the same for Dynamixel X-series servos (Koch, WidowX) | not yet run on hardware |
| `hardware/lerobot_to_csv.py`, `hardware/fit_lerobot.jl` | convert episodes of a LeRobot dataset and fit them | `lerobot/svla_so101_pickplace` from the Hugging Face hub |

The loggers move a joint only with `--move`, by at most 0.15 rad either side of where
it started, and switch the motor off when they end. Try one first on a single servo
with nothing attached.

For a good fit: start at rest, log at 100 Hz or more, keep clear of the joint limits,
and make the steps large enough that the motor reaches its torque limit. Fit step logs
together with a minute of ordinary teleoperation: on the real SO-101 that set of values
is the best on hand-moved motion and costs 0.3 mrad on step moves, and it is the one
shipped in the Python package. If the arm will carry something, add a log or two with
the load; its mass need not be known (`fit_payload` estimates it). LeRobot datasets are
usually 30 frames per second, which is slow for motor gains.
