"""The fitting functions, which run in Julia (ActuatorID.jl). Julia is installed on
first use if it is missing, which takes a few minutes once.

    import actuatorid

    log = actuatorid.load_log("wrist_roll.csv")                  # columns t, command, angle
    result = actuatorid.fit(log, stiff=True, hold=True)          # a hobby servo
    print(result["time_constant"], result["params"]["delay"])
    predicted = actuatorid.simulate(result, log["t"], log["command"], angle0=log["angle"][0])

A whole arm, in physical units, with the MuJoCo lines to paste into a model:

    result = actuatorid.fit_arm("arm.toml", [log], start)        # see fit_arm
    print(result["mujoco_xml"])
"""

import os

# Julia on all cores: logs and windows of a whole-arm fit are simulated in parallel.
# Has to be set before Julia starts; your own setting wins.
os.environ.setdefault("PYTHON_JULIACALL_THREADS", "auto")
os.environ.setdefault("PYTHON_JULIACALL_HANDLE_SIGNALS", "yes")

import numpy as np
from juliacall import Main as jl

from .sim import describe_acceleration  # noqa: F401  (kept here for old imports)

if os.environ.get("ACTUATORID_JL_PATH"):  # use a local checkout of the Julia package, for development
    jl.seval("import Pkg")
    jl.Pkg.develop(path=os.environ["ACTUATORID_JL_PATH"])
jl.seval("using ActuatorID")

_FIELDS = [str(name) for name in jl.seval("fieldnames(ServoParams)")]


def load_log(path):
    """Read a CSV with the columns t, command and angle into a dict of arrays.

    Example:

        import actuatorid

        log = actuatorid.load_log("wrist_roll.csv")
        sorted(log)                           # ['angle', 'command', 't'], numpy arrays
    """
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

    Example:

        import actuatorid

        log = actuatorid.load_log("wrist_roll.csv")
        result = actuatorid.fit(log, stiff=True, hold=True)
        result["rmse"]                        # error left, rad
        result["time_constant"]               # s, with result["time_constant_stderr"]
        result["params"]["delay"], result["stderr"]["delay"]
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
    """Angles the fitted joint would reach for the commands `command` at the times `t`.

    Example:

        import actuatorid

        result = actuatorid.fit(log, stiff=True)
        angles = actuatorid.simulate(result, log["t"], log["command"])   # numpy array, like log["angle"]
    """
    params = result["params"] if "params" in result else result
    p = jl.ServoParams(**{name: float(params[name]) for name in _FIELDS})
    command = np.asarray(command, float)
    start = float(command[0] if angle0 is None else angle0)
    angles = jl.simulate(p, jl.collect(np.asarray(t, float)), jl.collect(command), angle0=start, hold=hold)
    return np.asarray(angles, dtype=float)


_SERVO = [str(name) for name in jl.seval("fieldnames(JointServo)")]
_DEFAULT_FREE = [name for name in _SERVO if name != "kp_load"]  # the load-dependent gain is fitted only when asked for
# a limit as Julia takes it: nothing, or one number per joint, Inf where there is none
_limits = jl.seval("a -> (v = collect(Float64, a); all(isinf, v) ? nothing : v)")


def _per_joint(acceleration, joints):
    """None, one limit or one per joint (None, 0 or inf: no limit) as one float per joint."""
    values = acceleration if np.ndim(acceleration) else [acceleration] * joints
    return np.array([float(a) if a else np.inf for a in values])


_fit_arm = jl.seval("""
function (path, ts, commands, angles, start, free, tie_armature, hold, window, iterations, acceleration, tolerance, errors, separately)
    arm, joints = load_arm(path)
    names = [joint["name"] for joint in joints]
    logs = [(; t = collect(Float64, t), commands = Matrix{Float64}(u), angles = Matrix{Float64}(q)) for (t, u, q) in zip(ts, commands, angles)]
    servos = [JointServo(; (Symbol(k) => Float64(v) for (k, v) in joint)...) for joint in start]
    options = (; start = servos, hold, solver = :semi_implicit, tie_armature, free = Tuple(Symbol.(free)), iterations, window, errors)
    tolerance === nothing || (options = (; options..., tolerance))
    each(a) = a === nothing ? fill(Inf, length(arm)) : a isa Number ? fill(Float64(a), length(arm)) : collect(Float64, a)
    function fitted(logs)
        if acceleration == "fit"
            found = fit_acceleration(arm, logs; options...)  # an ActuatorID before the fourth value returns three
            chosen, result, tried = found
            ends = length(found) > 3 ? found[4] : []
        else
            chosen, result, tried, ends = acceleration, fit_arm(arm, logs; acceleration, options...), [], []
        end
        return names, result, mujoco_xml(names, result.servos), each(chosen), [(each(a), e) for (a, e) in tried], [(each(a), e) for (a, e) in ends]
    end
    # logs fitted alone run side by side: a short log has too few windows to fill the threads
    return separately ? fetch.([Threads.@spawn fitted([log]) for log in logs]) : [fitted(logs)]
end
""")


def fit_arm(arm_toml, logs, start, free=None, tie_armature=True, hold=True, window=float("inf"), iterations=100, acceleration=None,
            tolerance=None, errors=True, separately=False):
    """Fit the actuators of a whole arm, all joints moving at once.

    `arm_toml` describes the links (as `validation/mujoco_arm.py` writes it from a
    MuJoCo model). Each log is a dict with `t` and the arrays `commands` and `angles`,
    one row per sample and one column per joint, in radians as the model measures
    them. `start` is one dict per joint with the starting values of `kp`, `kv`,
    `damping`, `friction`, `limit`, `delay` and `armature` (and optionally `kp_load`);
    `free` names the values to fit (default: all but `kp_load`, the load-dependent gain). `window`, in seconds, cuts longer logs into pieces that are
    fitted in parallel: use about 10 for teleoperated episodes. `acceleration` (rad/s^2, one
    number or one per joint) puts the servos' acceleration limit in front of the motors
    (SO101_ACCELERATION on the SO-101); "fit" chooses it on these logs, per joint if the
    servos differ. `tolerance` stops the search once a step improves the squared error by less
    than that share (default: Julia's, 1e-4 when choosing the limit); `errors=False` skips the
    standard errors (nan), which cost about one step of the search. `separately=True` fits every
    log alone, all at once, and returns a list of such dicts, one per log.

    Returns a dict with `joints` (name, fitted values and standard errors of every
    joint), `rmse` per joint in radians, `converged`, and `mujoco_xml`, the joint and
    actuator lines to paste into a MuJoCo model. `acceleration` is the limit of every joint
    (inf: none) as `simulate_arm` and `FirmwareRamp` take it, `tried` what "fit" compared:
    pairs of such limits and the error left after a short screening fit, in radians, and
    `finished` the same for the two or three it then fitted to the end, best first.

    Example:

        import actuatorid
        from actuatorid.lerobot import episodes

        logs = episodes("file-000.parquet", units="degrees")
        start = [{k: v for k, v in joint.items() if k != "name"} for joint in actuatorid.load_values().values()]
        result = actuatorid.fit_arm("arm.toml", logs, start, window=10.0, acceleration="fit")
        result["rmse"]                        # error left per joint, rad
        print(result["mujoco_xml"])           # joint and actuator lines for the MuJoCo model
        actuatorid.save_values(result["joints"], "my_arm.toml")
    """
    if isinstance(logs, dict):
        logs = [logs]
    as_list = jl.seval("(items...) -> collect(Any, items)")
    fits = _fit_arm(
        str(arm_toml),
        as_list(*[np.asarray(log["t"], float) for log in logs]),
        as_list(*[np.asarray(log["commands"], float) for log in logs]),
        as_list(*[np.asarray(log["angles"], float) for log in logs]),
        as_list(*[jl.Dict({k: v for k, v in joint.items() if k in _SERVO}) for joint in start]),  # files may hold names and notes
        as_list(*(free or _DEFAULT_FREE)),
        tie_armature,
        hold,
        float(window),
        int(iterations),
        "fit" if isinstance(acceleration, str) and acceleration == "fit" else _limits(_per_joint(acceleration, len(start))),
        None if tolerance is None else float(tolerance),
        bool(errors),
        bool(separately),
    )
    out = []
    for names, result, xml, limits, tried, ends in fits:
        joints = [
            {"name": str(name), "values": {f: float(getattr(servo, f)) for f in _SERVO}, "stderr": {f: float(getattr(error, f)) for f in _SERVO}}
            for name, servo, error in zip(names, result.servos, result.stderr)
        ]
        out.append({"joints": joints, "rmse": [float(v) for v in result.rmse], "converged": bool(result.converged), "mujoco_xml": str(xml),
                    "acceleration": np.asarray(limits, dtype=float), "tried": [(np.asarray(a, dtype=float), float(e)) for a, e in tried],
                    "finished": [(np.asarray(a, dtype=float), float(e)) for a, e in ends]})
    return out if separately else out[0]


_simulate_arm = jl.seval("""
function (path, servos, t, commands, angles0, hold, acceleration)
    arm, _ = load_arm(path)
    servos = [JointServo(; (Symbol(k) => Float64(v) for (k, v) in joint)...) for joint in servos]
    return simulate_arm(arm, servos, collect(Float64, t), Matrix{Float64}(commands); angles0 = collect(Float64, angles0), hold, solver = :semi_implicit,
                        acceleration)
end
""")


def simulate_arm(arm_toml, joints, t, commands, angles0=None, hold=True, acceleration=None):
    """Angles of all joints for the given commands. `joints` is `fit_arm(...)["joints"]`, or one dict of values per joint.

    Example:

        import actuatorid

        angles = actuatorid.simulate_arm("arm.toml", result["joints"], log["t"], log["commands"])
        angles.shape                          # (len(log["t"]), joints), rad
    """
    values = [{k: v for k, v in joint.get("values", joint).items() if k in _SERVO} for joint in joints]
    as_list = jl.seval("(items...) -> collect(Any, items)")
    commands = np.asarray(commands, float)
    start = commands[0] if angles0 is None else np.asarray(angles0, float)
    return np.asarray(_simulate_arm(str(arm_toml), as_list(*[jl.Dict(v) for v in values]), np.asarray(t, float), commands, start, hold, _limits(_per_joint(acceleration, len(values)))))
