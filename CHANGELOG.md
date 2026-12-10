# Changelog

## 0.1.0 (2026-12-10)

First release.

- Joint model with motor gains, torque limit, viscous and Coulomb friction, command delay and gravity load.
- `fit` with exact gradients through the ODE solver, several starting points and standard errors.
- `report` writes a self-contained HTML page of a fit; `bin/fit_log.jl` runs a fit from the command line.
- `drift` compares two fits of the same joint.
- CSV logs, a test signal and synthetic logs with known parameters.
- Validation against the SO-101 model in MuJoCo at 100 and 500 Hz.
- A serial logger for Feetech STS servos, not yet run on hardware.
