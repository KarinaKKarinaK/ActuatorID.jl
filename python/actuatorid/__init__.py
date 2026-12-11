"""Fit what a robot servo really does from logged motion.

A thin Python interface to the Julia package ActuatorID.jl. Julia is installed on
first use if it is missing.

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

if os.environ.get("ACTUATORID_JL_PATH"):  # use a local checkout of the Julia package, for development
    jl.seval("import Pkg")
    jl.Pkg.develop(path=os.environ["ACTUATORID_JL_PATH"])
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


_SERVO = [str(name) for name in jl.seval("fieldnames(JointServo)")]
_fit_arm = jl.seval("""
function (path, ts, commands, angles, start, free, tie_armature, hold, window, iterations)
    arm, joints = load_arm(path)
    names = [joint["name"] for joint in joints]
    logs = [(; t = collect(Float64, t), commands = Matrix{Float64}(u), angles = Matrix{Float64}(q)) for (t, u, q) in zip(ts, commands, angles)]
    servos = [JointServo(; (Symbol(k) => Float64(v) for (k, v) in joint)...) for joint in start]
    result = fit_arm(arm, logs; start = servos, hold, solver = :semi_implicit, tie_armature, free = Tuple(Symbol.(free)), iterations, window)
    return names, result, mujoco_xml(names, result.servos)
end
""")


def fit_arm(arm_toml, logs, start, free=None, tie_armature=True, hold=True, window=float("inf"), iterations=100):
    """Fit the actuators of a whole arm, all joints moving at once.

    `arm_toml` describes the links (as `validation/mujoco_arm.py` writes it from a
    MuJoCo model). Each log is a dict with `t` and the arrays `commands` and `angles`,
    one row per sample and one column per joint, in radians as the model measures
    them. `start` is one dict per joint with the starting values of `kp`, `kv`,
    `damping`, `friction`, `limit`, `delay` and `armature`; `free` names the values
    to fit (default: all). `window`, in seconds, cuts longer logs into pieces that are
    fitted in parallel: use about 10 for teleoperated episodes.

    Returns a dict with `joints` (name, fitted values and standard errors of every
    joint), `rmse` per joint in radians, `converged`, and `mujoco_xml`, the joint and
    actuator lines to paste into a MuJoCo model.
    """
    if isinstance(logs, dict):
        logs = [logs]
    as_list = jl.seval("(items...) -> collect(Any, items)")
    names, result, xml = _fit_arm(
        str(arm_toml),
        as_list(*[np.asarray(log["t"], float) for log in logs]),
        as_list(*[np.asarray(log["commands"], float) for log in logs]),
        as_list(*[np.asarray(log["angles"], float) for log in logs]),
        as_list(*[jl.Dict(joint) for joint in start]),
        as_list(*(free or _SERVO)),
        tie_armature,
        hold,
        float(window),
        int(iterations),
    )
    joints = [
        {"name": str(name), "values": {f: float(getattr(servo, f)) for f in _SERVO}, "stderr": {f: float(getattr(error, f)) for f in _SERVO}}
        for name, servo, error in zip(names, result.servos, result.stderr)
    ]
    return {"joints": joints, "rmse": [float(v) for v in result.rmse], "converged": bool(result.converged), "mujoco_xml": str(xml)}


class DelayedCommands:
    """Hold back each actuator's command by its fitted delay.

    MuJoCo has no actuator delay, and a real servo reacts 10 to 35 ms after a command
    is sent. Without the delay a simulation is several mrad further from the real arm,
    and a policy trained in it never meets the lag it will have on the robot.

        delayed = actuatorid.DelayedCommands([j["values"]["delay"] for j in result["joints"]], model.opt.timestep)
        while running:
            data.ctrl[:] = delayed(action)       # once per simulation step
            mujoco.mj_step(model, data)

    Call `reset()` when the simulation is reset. Until a command is old enough, the
    first command given is used.
    """

    def __init__(self, delays, timestep):
        self.steps = [max(0, round(delay / timestep)) for delay in delays]
        self.history = []

    def reset(self):
        self.history = []

    def __call__(self, command):
        self.history.append(np.array(command, dtype=float))
        del self.history[: -(max(self.steps) + 1)]
        return np.array([self.history[max(len(self.history) - 1 - steps, 0)][i] for i, steps in enumerate(self.steps)])


_simulate_arm = jl.seval("""
function (path, servos, t, commands, angles0, hold)
    arm, _ = load_arm(path)
    servos = [JointServo(; (Symbol(k) => Float64(v) for (k, v) in joint)...) for joint in servos]
    return simulate_arm(arm, servos, collect(Float64, t), Matrix{Float64}(commands); angles0 = collect(Float64, angles0), hold, solver = :semi_implicit)
end
""")


def simulate_arm(arm_toml, joints, t, commands, angles0=None, hold=True):
    """Angles of all joints for the given commands. `joints` is `fit_arm(...)["joints"]`, or one dict of values per joint."""
    values = [joint.get("values", joint) for joint in joints]
    as_list = jl.seval("(items...) -> collect(Any, items)")
    commands = np.asarray(commands, float)
    start = commands[0] if angles0 is None else np.asarray(angles0, float)
    return np.asarray(_simulate_arm(str(arm_toml), as_list(*[jl.Dict(v) for v in values]), np.asarray(t, float), commands, start, hold))
