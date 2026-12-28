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
function (path, ts, commands, angles, start, free, tie_armature, hold, window, iterations, acceleration, tolerance, errors, separately, prior)
    arm, joints = load_arm(path)
    names = [joint["name"] for joint in joints]
    logs = [(; t = collect(Float64, t), commands = Matrix{Float64}(u), angles = Matrix{Float64}(q)) for (t, u, q) in zip(ts, commands, angles)]
    servos = [JointServo(; (Symbol(k) => Float64(v) for (k, v) in joint)...) for joint in start]
    options = (; start = servos, hold, solver = :semi_implicit, tie_armature, free = Tuple(Symbol.(free)), iterations, window, errors)
    tolerance === nothing || (options = (; options..., tolerance))
    iszero(prior) || (options = (; options..., prior))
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
            tolerance=None, errors=True, separately=False, prior=0.0):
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
    log alone, all at once, and returns a list of such dicts, one per log. `prior` (rad, default 0: off)
    adds a weak pull toward `start`, as Julia's `fit_arm` takes it.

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
        float(prior),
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


# The firmware-emulating model (opt-in): the STS3215's own position loop with its registers, only the motor fitted.
_REGISTERS = ["P", "D", "I", "bias", "dead_cw", "dead_ccw", "torque_limit", "acceleration", "d_period", "counts", "volts"]
_FIRMWARE = [str(name) for name in jl.seval("fieldnames(FirmwareServo)")]

_registers = jl.seval("""
function (registers)
    registers === nothing && return FirmwareRegisters()
    registers isa AbstractString && return load_registers(registers)
    return FirmwareRegisters(; (Symbol(k) => (v isa AbstractVector ? collect(v) : v) for (k, v) in registers)...)
end
""")


def _registers_arg(registers):
    """None (the SO-101 follower's registers), a TOML path, or a dict of register name to value(s), for Julia."""
    if registers is None or isinstance(registers, (str, os.PathLike)):
        return _registers(None if registers is None else str(registers))
    unknown = set(registers) - set(_REGISTERS)
    if unknown:
        raise ValueError(f"unknown registers {sorted(unknown)}; known: {_REGISTERS}")
    as_list = jl.seval("(items...) -> collect(Any, items)")
    return _registers(jl.Dict({k: (as_list(*[float(x) if k in ("acceleration",) else int(x) for x in v]) if np.ndim(v) else v)
                               for k, v in registers.items()}))


def registers_dict(registers):
    """A Julia FirmwareRegisters as a dict of lists, the form `fit_firmware` returns and takes.

    Example:

        import actuatorid

        registers_dict(actuatorid.core._registers_arg(None))["P"]   # [16, 32, 32, 16, 16, 16]
    """
    out = {}
    for name in _REGISTERS:
        value = getattr(registers, name)
        out[name] = [float(v) if name == "acceleration" else int(v) for v in value] if name not in ("d_period", "counts", "volts") else (
            int(value) if name == "d_period" else float(value))
    return out


_julia_logs = jl.seval("""
function (ts, commands, angles, volts)
    map(zip(ts, commands, angles, volts)) do (t, u, q, v)
        log = (; t = collect(Float64, t), commands = Matrix{Float64}(u), angles = Matrix{Float64}(q))
        v === nothing ? log : (; log..., volts = Matrix{Float64}(v))
    end
end
""")

_fit_firmware = jl.seval("""
function (path, logs, start, registers, window, iterations, tolerance)
    arm, joints = load_arm(path)
    names = [joint["name"] for joint in joints]
    servos = map(start) do joint
        values = Dict(Symbol(k) => Float64(v) for (k, v) in joint)
        haskey(values, :tau) ? FirmwareServo(; (k => v for (k, v) in values if k in fieldnames(FirmwareServo))...) :
            FirmwareServo(JointServo(; (k => v for (k, v) in values if k in fieldnames(JointServo))...))
    end
    return names, fit_firmware(arm, collect(logs); start = servos, registers, window, iterations, tolerance)
end
""")


def fit_firmware(arm_toml, logs, start, registers=None, window=10.0, iterations=40, tolerance=1e-4):
    """Fit the firmware-emulating model of a Feetech STS3215 arm: the servo's own position loop, with
    the controller read from `registers` (None: the SO-101 follower's; a TOML path; or a dict such as
    {"P": [8, 16, 16, 8, 8, 8]}), and only the motor and friction values fitted, with one rotor inertia
    shared by all joints. Opt-in; `fit_arm` is the default model.

    Logs are as for `fit_arm`, optionally with `volts` (one column per joint, the measured supply
    voltage). `start` is one dict per joint: firmware values (`tau`, `kemf`, ...) or a `fit_arm`
    start (`kv` becomes `kemf`, `tau` starts at 3 N m). The fit is 1.5 to 3 times slower than `fit_arm`.

    Returns a dict with `joints` (name and fitted values of every joint), `rmse` per joint in
    radians, `converged` and `registers` (dict of lists). There is no MuJoCo or Isaac Lab form.

    Example:

        import actuatorid

        result = actuatorid.fit_firmware("so101.toml", logs, start)
        actuatorid.save_firmware(result, "my_arm.toml")
    """
    if isinstance(logs, dict):
        logs = [logs]
    as_list = jl.seval("(items...) -> collect(Any, items)")
    julia_logs = _julia_logs(as_list(*[np.asarray(log["t"], float) for log in logs]), as_list(*[np.asarray(log["commands"], float) for log in logs]),
                             as_list(*[np.asarray(log["angles"], float) for log in logs]),
                             as_list(*[None if log.get("volts") is None else np.asarray(log["volts"], float) for log in logs]))
    names, result = _fit_firmware(str(arm_toml), julia_logs, as_list(*[jl.Dict({k: float(v) for k, v in joint.items() if k in _SERVO + _FIRMWARE})
                                                                       for joint in start]),
                                  _registers_arg(registers), float(window), int(iterations), float(tolerance))
    joints = [{"name": str(name), "values": {f: float(getattr(servo, f)) for f in _FIRMWARE}} for name, servo in zip(names, result.servos)]
    return {"joints": joints, "rmse": [float(v) for v in result.rmse], "converged": bool(result.converged), "registers": registers_dict(result.registers)}


_simulate_firmware = jl.seval("""
function (path, servos, t, commands, angles0, registers, volts)
    arm, _ = load_arm(path)
    servos = [FirmwareServo(; (Symbol(k) => Float64(v) for (k, v) in joint)...) for joint in servos]
    return simulate_firmware(arm, servos, collect(Float64, t), Matrix{Float64}(commands); registers, angles0 = collect(Float64, angles0),
                             volts = volts === nothing ? nothing : Matrix{Float64}(volts))
end
""")


def simulate_firmware(arm_toml, joints, t, commands, angles0=None, registers=None, volts=None):
    """Angles of all joints with the firmware model. `joints` is `fit_firmware(...)["joints"]` or `load_firmware(...)["joints"]`;
    `registers` as for `fit_firmware` (a dict from it works); `volts` the measured supply voltage, one column per joint.

    Example:

        import actuatorid

        fitted = actuatorid.load_firmware("my_arm.toml")
        angles = actuatorid.simulate_firmware("so101.toml", fitted["joints"], log["t"], log["commands"], registers=fitted["registers"])
    """
    values = [{k: v for k, v in joint.get("values", joint).items() if k in _FIRMWARE} for joint in joints]
    as_list = jl.seval("(items...) -> collect(Any, items)")
    commands = np.asarray(commands, float)
    start = commands[0] if angles0 is None else np.asarray(angles0, float)
    return np.asarray(_simulate_firmware(str(arm_toml), as_list(*[jl.Dict(v) for v in values]), np.asarray(t, float), commands, start,
                                         _registers_arg(registers), None if volts is None else np.asarray(volts, float)))


def save_firmware(result, path):
    """Write a `fit_firmware` result (joints and registers) to a TOML file that `load_firmware` reads.

    Example:

        import actuatorid

        actuatorid.save_firmware(result, "my_arm.toml")   # model = "firmware", [registers], [[joint]]
    """
    as_list = jl.seval("(items...) -> collect(Any, items)")
    servos = as_list(*[jl.FirmwareServo(*[float(j["values"][f]) for f in _FIRMWARE]) for j in result["joints"]])
    jl.save_firmware(str(path), as_list(*[j["name"] for j in result["joints"]]), jl.seval("s -> [s...]")(servos),
                     _registers_arg(result.get("registers")))
    return path


def load_firmware(path):
    """Joints and registers from a file written by `save_firmware`, in the form `fit_firmware` returns.

    Example:

        import actuatorid

        fitted = actuatorid.load_firmware("my_arm.toml")
        fitted["registers"]["P"], fitted["joints"][0]["values"]["tau"]
    """
    names, servos, registers = jl.load_firmware(str(path))
    joints = [{"name": str(n), "values": {f: float(getattr(s, f)) for f in _FIRMWARE}} for n, s in zip(names, servos)]
    return {"joints": joints, "registers": registers_dict(registers)}


_compensate = jl.seval("""
function (path, servos, t, commands, angles0, acceleration, lower, upper, margin, knot, horizon, smoothness, iterations)
    arm, _ = load_arm(path)
    servos = [JointServo(; (Symbol(k) => Float64(v) for (k, v) in joint)...) for joint in servos]
    bound(b) = b === nothing ? nothing : collect(Float64, b)
    return compensate(arm, servos, collect(Float64, t), Matrix{Float64}(commands); angles0 = collect(Float64, angles0), hold = true,
                      acceleration, lower = bound(lower), upper = bound(upper), margin, knot, horizon, smoothness, iterations)
end
""")


def compensate(arm_toml, joints, t, path, acceleration=None, lower=None, upper=None, margin=0.2, knot=0.04, horizon=0.8,
               smoothness=1e-6, iterations=30):
    """Feedforward compensation: the commands that make the simulated arm follow `path` (rad, one row per sample of `t`,
    one column per joint) as closely as it can, making up for the fitted delay, friction, firmware ramp
    (`acceleration`, rad/s^2, one per joint or one number) and torque limit. Commands stay within `lower` and `upper`
    (rad per joint; by default `margin` beyond the path's own range). See the Julia `compensate` for the method.
    Returns a dict: `commands`, `angles` and `rmse` (rad per joint) with them, `raw_angles` and `raw_rmse` with the path
    itself sent, `iterations`, `converged`.

    Example:

        import numpy as np
        import actuatorid
        from actuatorid.sim import acceleration_limits, load_values

        values = list(load_values("library:sts3215-follower").values())
        t = np.arange(0, 3, 0.01)
        path = np.tile([0.0, -0.5, 0.3, 0.0, 0.0, 0.5], (len(t), 1))
        path[:, 1] += 0.3 * np.sin(2 * np.pi * t)
        result = actuatorid.compensate("so101.toml", values, t, path, acceleration=acceleration_limits("library:sts3215-follower"))
        result["raw_rmse"], result["rmse"]          # rad per joint: path sent as is, compensated commands
    """
    values = [{k: v for k, v in joint.get("values", joint).items() if k in _SERVO} for joint in joints]
    as_list = jl.seval("(items...) -> collect(Any, items)")
    path = np.asarray(path, float)
    bound = lambda b: None if b is None else np.broadcast_to(np.asarray(b, float), (path.shape[1],)).copy()
    result = _compensate(str(arm_toml), as_list(*[jl.Dict(v) for v in values]), np.asarray(t, float), path, path[0],
                         _limits(_per_joint(acceleration, len(values))), bound(lower), bound(upper), float(margin), float(knot),
                         float(horizon), float(smoothness), int(iterations))
    out = {key: np.asarray(getattr(result, key)) for key in ("commands", "angles", "raw_angles", "rmse", "raw_rmse")}
    return out | {"iterations": int(result.iterations), "converged": bool(result.converged)}
