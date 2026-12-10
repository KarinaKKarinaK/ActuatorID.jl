# Changelog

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
