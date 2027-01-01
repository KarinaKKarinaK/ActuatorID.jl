---
title: ActuatorID
colorFrom: green
colorTo: gray
sdk: docker
app_port: 7860
pinned: true
license: mit
short_description: SO-100, SO-101 and Koch servo calibration for MuJoCo
tags:
  - koch
  - robotics
  - lerobot
  - so101
  - so100
  - so-arm100
  - mujoco
  - sim-to-real
  - system-identification
  - actuator
  - servo
  - feetech
  - sts3215
  - calibration
  - julia
  - robot-learning
  - reinforcement-learning
  - simulation
  - physics
  - digital-twin
  - embodied-ai
  - imitation-learning
  - robot-arm
  - open-source-hardware
  - gradio
datasets:
  - karinakk/actuatorid-values
---

# ActuatorID: servo calibration for SO-100, SO-101 and Koch arms

The stock MuJoCo model of the SO-101 is about 50 mrad off a real arm, mostly because of the servos: gain,
friction, torque limit, delay and the firmware's acceleration ramp. This Space fits those values for every
joint of your arm and gives you a model that matches it.

<p align="center"><img src="https://raw.githubusercontent.com/KarinaKKarinaK/ActuatorID.jl/main/docs/so101_three_arms.gif" width="860" alt="Animated MuJoCo replay of one run of a real SO-101: the real arm, the stock MuJoCo model and the calibrated model move side by side. The stock model's gripper is off by up to 51 mm, the calibrated one by 8 mm."></p>

<p align="center">One real run, kept out of every fit, replayed in MuJoCo: the real arm, the stock model (gold) and the calibrated model (green).</p>

**How to use it**

1. Enter a public LeRobot dataset of an SO-100, SO-101 or Koch v1.1 follower (for example `user/so101_pick_place`) and
   pick 2 to 6 episodes, or upload logs: CSV files from `actuatorid calibrate --record`, or LeRobot parquet files.
2. Click Fit. A fit takes one to seven minutes, depending on how much data you give it.
3. Read the passport: each joint's values with error bars, how they compare with 60 public arms, and the error
   on an episode kept out of the fit.
4. Download the values (TOML), the MuJoCo actuators (XML) and the passport. Use them in MuJoCo, Isaac Lab, mjlab
   or Genesis with the `actuatorid` Python package.

**Good to know**

- Teleoperation datasets recorded at 30 fps pin fewer values than the short recorded routine. For values to rely
  on, record your own arm: `pip install actuatorid`, then `actuatorid calibrate --record PORT --model so101`.
- One fit runs at a time. Limits: 2 to 6 episodes, or 2 to 8 files (20 MB each, 60 MB in all), up to 20000
  samples per fit.
- Nothing you upload is stored or shared: logs are deleted after the fit, and results are kept for an hour so you can download them.

Code, documentation and benchmarks: [github.com/KarinaKKarinaK/ActuatorID.jl](https://github.com/KarinaKKarinaK/ActuatorID.jl).
Public fitted values of other arms: [karinakk/actuatorid-values](https://huggingface.co/datasets/karinakk/actuatorid-values).

Run it yourself: `docker build -t actuatorid-space . && docker run -p 7860:7860 actuatorid-space`.
