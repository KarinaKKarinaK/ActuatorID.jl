# ActuatorID.jl

Make your simulated robot arm move like the real one. ActuatorID fits the gains, torque
limit, friction, delay and rotor inertia of every joint of an arm from logged motion,
with error bars, and writes them for MuJoCo, URDF, Isaac Lab, mjlab and Genesis.

The fitting runs in Julia. The Python package `actuatorid` calls it and also holds
everything that needs only Python: measured SO-101 values, MuJoCo helpers, exporters
and a dataset check.

## Install

```sh
pip install actuatorid               # Python; add [arm], [mujoco] or [lerobot] for those parts
```

```julia
using Pkg
Pkg.add("ActuatorID")                # Julia 1.10 or newer
```

## A first fit

```julia
using ActuatorID, Random

p = ServoParams(; k = 400.0, kv = 30.0, b = 2.0, c = 1.0, limit = 60.0, delay = 0.01)
log = synthetic_log(p; rng = Xoshiro(1))      # a known joint, with encoder noise
result = fit(log.t, log.command, log.angle)
result.params.k                                # 408.2, the true value is 400
```

For a real arm, see the [README](https://github.com/KarinaKKarinaK/ActuatorID.jl#readme),
the [usage guide](https://github.com/KarinaKKarinaK/ActuatorID.jl/blob/main/docs/USAGE.md)
and the [calibration guide](https://github.com/KarinaKKarinaK/ActuatorID.jl/blob/main/docs/CALIBRATE.md).

## Reference

- [Julia API](api.md): every exported function and type, with an example.
- [Python API](python.md): the `actuatorid` package and its command line tools.

## Getting help

Open an issue on [GitHub](https://github.com/KarinaKKarinaK/ActuatorID.jl/issues) for bugs
and questions. Say which version and arm you used, and paste the output of `actuatorid-check`
for the logs you fitted.
