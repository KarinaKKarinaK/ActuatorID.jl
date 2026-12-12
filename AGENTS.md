# ActuatorID.jl

Julia package: fits actuator values (gains, torque limit, friction, delay, rotor inertia) of robot joints from logs, exports to MuJoCo/URDF. Thin Python wrapper in `python/`.

- Install: `julia --project -e 'using Pkg; Pkg.instantiate()'`
- Test: `julia -t auto --project -e 'using Pkg; Pkg.test()'` (about 2 min)
- Run: `julia --project bin/identify.jl log.csv --out results`
- `src/` model, fits, arm dynamics; `test/` tests; `hardware/` real SO-101 loggers, logs and results; `benchmark/` BAM, mujoco.sysid, JAX, SciPy comparisons; `validation/` MuJoCo checks.
- Python package in `python/`: `actuatorid.sim` and `actuatorid.export` (Isaac Lab, randomization ranges; no Julia) and the fitting functions in `core.py` (Julia via juliacall, loaded lazily). Tests: `python python/test_export.py` (fast), `python python/test_actuatorid.py`.
- `notebooks/quickstart.ipynb` is the Colab quick start.
- README figures: `python docs/make_figures.py path/to/so101_new_calib.xml`.
- Every number in README and docs comes from a script named next to it. Rerun it before changing a number.
- Real-arm results use `solver = :semi_implicit`; do not switch them without rerunning `hardware/second_day.sh` and `hardware/natural_motion.sh`.
