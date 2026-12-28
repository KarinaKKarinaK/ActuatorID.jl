---
title: ActuatorID
colorFrom: green
colorTo: gray
sdk: docker
app_port: 7860
pinned: false
license: mit
short_description: Actuator passport for an SO-100 or SO-101 arm
---

# ActuatorID passport

Fits the actuator values of every joint of an SO-100 or SO-101 (gains, torque limit, friction, delay, rotor inertia)
from a public LeRobot dataset or uploaded logs, and shows the passport page with the values and the error on a log
kept out of the fit. Download the values TOML, the MuJoCo actuators XML and the passport.

Code, docs and the full command line tool: https://github.com/KarinaKKarinaK/ActuatorID.jl

Limits on this free Space: one fit at a time, 2 to 6 episodes or 2 to 8 files (20 MB each, 60 MB in all),
up to 20000 samples (rows) per fit, a full recorded routine. Values from low-fps teleoperation are less pinned than from a recorded routine
(`actuatorid calibrate --record PORT`).

Run locally: `docker build -t actuatorid-space . && docker run -p 7860:7860 actuatorid-space`, or
`pip install -r requirements.txt && actuatorid setup && python app.py`. Test the input checks: `python test_checks.py`.
