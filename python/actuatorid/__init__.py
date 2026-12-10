"""Fit what a robot servo really does from logged motion.

A thin Python interface to the Julia package ActuatorID.jl. Julia is installed on
first use if it is missing.

    import actuatorid

    log = actuatorid.load_log("wrist_roll.csv")                  # columns t, command, angle
    result = actuatorid.fit(log, stiff=True, hold=True)          # a hobby servo
    print(result["time_constant"], result["params"]["delay"])
    predicted = actuatorid.simulate(result, log["t"], log["command"], angle0=log["angle"][0])
"""

import numpy as np
from juliacall import Main as jl

jl.seval("using ActuatorID")

_FIELDS = [str(name) for name in jl.seval("fieldnames(ServoParams)")]


def load_log(path):
    """Read a CSV with the columns t, command and angle into a dict of arrays."""
    data = np.genfromtxt(path, delimiter=",", names=True)
    return {name: np.asarray(data[name], dtype=float) for name in ("t", "command", "angle")}


def _julia_log(log):
    make = jl.seval("(t, command, angle) -> (; t = collect(Float64, t), command = collect(Float64, command), angle = collect(Float64, angle))")
    return make(np.asarray(log["t"], float), np.asarray(log["command"], float), np.asarray(log["angle"], float))


def fit(logs, stiff=False, hold=True, gravity=False):
    """Fit one joint to one log or a list of logs of it.

    Each log is a dict with `t` (seconds), `command` and `angle` (radians). Set
    `stiff=True` for a servo with its own stiff position controller (Feetech,
    Dynamixel), `gravity=True` for a joint that carries a load.

    Returns a dict: `params` and `stderr` (value and standard error of every model
    parameter; `inf` marks a value the log does not pin down, `nan` one that was not
    fitted), `rmse` in radians, `converged`, and for a stiff fit `time_constant` and
    `time_constant_stderr` in seconds.
    """
    if isinstance(logs, dict):
        logs = [logs]
    vector = jl.seval("(logs...) -> collect(logs)")(*[_julia_log(log) for log in logs])
    result = jl.fit(vector, stiff=stiff, hold=hold, gravity=gravity)
    out = {
        "params": {name: float(getattr(result.params, name)) for name in _FIELDS},
        "stderr": {name: float(getattr(result.stderr, name)) for name in _FIELDS},
        "rmse": float(result.rmse),
        "converged": bool(result.converged),
    }
    if stiff:
        out["time_constant"], out["time_constant_stderr"] = (float(v) for v in jl.time_constant(result))
    return out


def simulate(result, t, command, angle0=None, hold=True):
    """Angles the fitted joint would reach for the commands `command` at the times `t`."""
    params = result["params"] if "params" in result else result
    p = jl.ServoParams(**{name: float(params[name]) for name in _FIELDS})
    command = np.asarray(command, float)
    start = float(command[0] if angle0 is None else angle0)
    angles = jl.simulate(p, jl.collect(np.asarray(t, float)), jl.collect(command), angle0=start, hold=hold)
    return np.asarray(angles, dtype=float)
