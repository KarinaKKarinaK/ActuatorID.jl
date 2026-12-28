"""Use fitted values in MuJoCo. Plain Python: no Julia, so it is safe in a training loop.

    from actuatorid.sim import calibrated_model, DelayedCommands

    model, _ = calibrated_model("so101_new_calib.xml")   # the SO-101 values shipped here, delay included
    data = mujoco.MjData(model)
    data.ctrl[:] = first_command                         # e.g. the start pose
    prime(model, data)                                   # after every reset

The command delay goes into the model as MuJoCo's actuator `delay` (MuJoCo 3.5 and
newer). On older versions it comes back from `calibrated_model` for `DelayedCommands`.

A firmware-model values file (`actuatorid-calibrate --actuator firmware`) has no MuJoCo actuator
form; `firmware_controller` runs its servo loop in a MuJoCo step loop instead.

Or write a calibrated copy of the model file, for tools that load an XML:

    python -m actuatorid.sim so101_new_calib.xml so101_calibrated.xml
"""

import math
import sys
import tomllib
from pathlib import Path

import numpy as np

SO101_VALUES = Path(__file__).parent / "so101_calibrated.toml"


PRESETS = Path(__file__).parent / "presets"


def presets():
    """Names of the shipped presets: other people's arms, fitted on their public LeRobot datasets.

    Example:

        >>> from actuatorid.sim import presets
        >>> presets()[:2]
        ['so100_svla_pickplace', 'so101_decisionfacts']
    """
    return sorted(f.stem for f in PRESETS.glob("*.toml"))


def load_values(values=SO101_VALUES):
    """Fitted values per joint name, from a file written by `actuatorid-lerobot` or `save_servos`,
    or from a preset name such as "so101_rebeldot" (see `presets()`), or from a library entry
    such as "library:sts3215-follower" (see `actuatorid.library`).

    The default is a real SO-101 follower (Feetech STS3215 at 7.4 V), fitted on two step
    logs and one minute of teleoperation; see hardware/results in the repository.

    Example:

        >>> from actuatorid.sim import load_values
        >>> values = load_values()
        >>> list(values)
        ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']
        >>> round(values["shoulder_pan"]["kp"], 1)
        395.7
    """
    if isinstance(values, str) and not Path(values).exists() and (PRESETS / f"{values}.toml").exists():
        values = PRESETS / f"{values}.toml"
    elif isinstance(values, str) and values.startswith("library:"):
        from .library import path

        values = path(values)
    with open(values, "rb") as file:
        data = tomllib.load(file)
    if data.get("model") == "firmware":
        raise ValueError(f"{values} holds firmware-model values ({FIRMWARE_ONLY}); read them with actuatorid.load_firmware")
    return {joint["name"]: joint for joint in data["joint"]}


# why a firmware-model fit has no MuJoCo, Isaac Lab, mjlab or Genesis form
FIRMWARE_ONLY = ("the firmware model's integer-count servo loop, dead zone, start-force bias and D refreshed every few ticks have no "
                 "MuJoCo actuator, Isaac Lab, mjlab or Genesis form, so it is not exported; fit the default model (no --actuator) to export")
# how to simulate one in MuJoCo all the same
FIRMWARE_SIM = ("To simulate it in MuJoCo, run its servo loop next to the physics: with sim2servo, Robot(robot, model=xml, firmware=path) "
                "or `sim2servo run --firmware path`; or in your own step loop, control = actuatorid.sim.firmware_controller(model, path), "
                "then control(data, targets) before every mujoco.mj_step")


def save_values(joints, path):
    """Write `fit_arm(...)["joints"]` to a file that `load_values` and `calibrated_model` read.

    Example:

        >>> import os, tempfile
        >>> from actuatorid.sim import load_values, save_values
        >>> path = os.path.join(tempfile.mkdtemp(), "my_arm.toml")
        >>> save_values([{"name": "shoulder_pan", "values": {"kp": 395.7, "delay": 0.028}}], path)
        >>> load_values(path)
        {'shoulder_pan': {'name': 'shoulder_pan', 'kp': 395.7, 'delay': 0.028}}
    """
    with open(path, "w") as file:
        for joint in joints:
            file.write(f'[[joint]]\nname = "{joint["name"]}"\n' + "".join(f"{k} = {v:.10g}\n" for k, v in joint["values"].items()) + "\n")


def apply_values(spec, values=SO101_VALUES, native_delay=True):
    """Put fitted values into a `mujoco.MjSpec` whose joints and position actuators have the joint names.

    Sets armature, damping and friction loss of each joint, and gain, velocity gain, force
    range and command delay of its actuator. The delay uses MuJoCo's actuator `delay`, with a
    history buffer sized for the spec's timestep, so set the timestep first. Call `prime`
    after each reset. Returns the delay each actuator still needs from `DelayedCommands`,
    in the spec's order: zero, except on MuJoCo older than 3.5, which has no actuator delay.

    `native_delay=False` leaves the delay out of the spec and returns it, for MJX (MuJoCo
    on the GPU), which accepts the `delay` attribute but ignores it (checked on 3.10).

    Example:

        import mujoco
        from actuatorid.sim import apply_values

        spec = mujoco.MjSpec.from_file("so101_new_calib.xml")
        spec.option.timestep = 0.002          # first: it sizes the delay buffers
        delays = apply_values(spec, "my_arm.toml")
        model = spec.compile()
        delays                                # [0.0, 0.0, 0.0, 0.0, 0.0, 0.0] on MuJoCo 3.5 and newer
    """
    table = load_values(values) if isinstance(values, (str, Path)) else values
    delays = []
    for actuator in spec.actuators:
        joint = table.get(actuator.target)
        if joint is None:
            delays.append(0.0)
            continue
        body_joint = spec.joint(actuator.target)
        body_joint.armature, body_joint.damping = joint["armature"], [joint["damping"], 0.0, 0.0]
        body_joint.frictionloss = joint["friction"]
        gain, bias = np.array(actuator.gainprm), np.array(actuator.biasprm)
        gain[0], bias[1], bias[2] = joint["kp"], -joint["kp"], -joint["kv"]
        actuator.gainprm, actuator.biasprm = gain, bias
        actuator.forcerange, actuator.forcelimited = [-joint["limit"], joint["limit"]], True
        if native_delay and hasattr(actuator, "delay") and joint["delay"] > 0:
            actuator.delay, actuator.nsample = joint["delay"], math.ceil(joint["delay"] / spec.option.timestep - 1e-9) + 1
            delays.append(0.0)
        else:
            delays.append(joint["delay"])
    return delays


def calibrated_model(xml, values=SO101_VALUES, native_delay=True):
    """Load a MuJoCo model with fitted values in place. Returns the `MjModel` and the delays
    still to apply with `DelayedCommands` (zeros on MuJoCo 3.5 and newer, see `apply_values`;
    pass `native_delay=False` for MJX).

    Example:

        from actuatorid.sim import calibrated_model

        model, delays = calibrated_model("so101_new_calib.xml")                  # a real SO-101
        model, delays = calibrated_model("so101_new_calib.xml", "my_arm.toml")   # your own fit
        delays                                # [0.0, 0.0, 0.0, 0.0, 0.0, 0.0] on MuJoCo 3.5 and newer
    """
    import mujoco

    spec = mujoco.MjSpec.from_file(str(xml))
    delays = apply_values(spec, values, native_delay)
    return spec.compile(), delays


def prime(model, data, ctrl=None):
    """Fill each actuator's delay buffer with its current command (or `ctrl`). Call after every reset.

    Set `data.ctrl` (or pass `ctrl`) to the first command first: right after a reset
    `data.ctrl` is zero, and priming with zeros is no better than not priming.
    Without this MuJoCo feeds a delayed actuator zeros until its first real command is old
    enough, and the arm drops toward zero for the length of the delay. Raises if a buffer
    is too short for its delay, which happens when the timestep is lowered after compiling.

    Example:

        import mujoco
        from actuatorid.sim import calibrated_model, prime

        model, _ = calibrated_model("so101_new_calib.xml")
        data = mujoco.MjData(model)
        data.ctrl[:] = first_command
        prime(model, data)                    # after every reset, before the first mj_step
    """
    import mujoco

    ctrl = data.ctrl if ctrl is None else np.asarray(ctrl, dtype=float)
    for i in range(model.nu):
        samples = model.actuator_history[i, 0] if hasattr(model, "actuator_history") else 0
        if not samples:
            continue
        if (samples - 1) * model.opt.timestep < model.actuator_delay[i] - 1e-9:
            raise ValueError(f"actuator {i}: {samples} samples at {model.opt.timestep} s cannot hold a {model.actuator_delay[i]} s delay; set the timestep before compiling")
        mujoco.mj_initCtrlHistory(model, data, i, None, np.full(samples, ctrl[i]))


def motors(model, names):
    """The qpos address and the position actuator of each joint in `names`, in that order.
    Raises ValueError naming a joint the model lacks or that no actuator drives.

    Example:

        from actuatorid.sim import motors

        address, motor = motors(model, ["shoulder_pan", "elbow_flex"])
        data.qpos[address]                    # the angles of those two joints
        data.ctrl[motor] = target             # their commands
    """
    import mujoco

    address, motor = [], []
    for name in names:
        joint = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        found = [i for i in range(model.nu) if model.actuator_trntype[i] == mujoco.mjtTrn.mjTRN_JOINT and model.actuator_trnid[i, 0] == joint]
        if joint < 0 or not found:
            raise ValueError(f"the model has no joint {name}" if joint < 0 else f"no actuator of the model drives joint {name}")
        address.append(model.jnt_qposadr[joint])
        motor.append(found[0])
    return address, motor


def replay(model, names, t, commands, angles0):
    """Joint angles at the times `t` of a compiled MuJoCo model run as it is, from `angles0` at rest.

    Each joint's actuator gets the latest command of `commands` (one column per name in
    `names`). The model keeps its own timestep, integrator, contacts, control ranges and
    actuator delay, whose buffer is primed with the first command. For scoring a stock
    model on a log, as `actuatorid-calibrate --compare model.xml` does.

    Example:

        from actuatorid.sim import replay

        model = mujoco.MjModel.from_xml_path("so101_new_calib.xml")
        angles = replay(model, names, log["t"], log["commands"], log["angles"][0])
        angles.shape                          # (len(log["t"]), len(names)), rad
    """
    import mujoco

    address, motor = motors(model, names)
    t, commands = np.asarray(t, dtype=float) - t[0], np.asarray(commands, dtype=float)
    data = mujoco.MjData(model)
    data.qpos[address] = angles0
    data.ctrl[motor] = commands[0]
    prime(model, data)
    out, sample, h = np.zeros((len(t), len(names))), 0, model.opt.timestep
    for step in range(int(t[-1] / h) + 2):
        while sample < len(t) and t[sample] <= step * h + 1e-9:
            out[sample] = data.qpos[address]
            sample += 1
        data.ctrl[motor] = commands[sample - 1]
        mujoco.mj_step(model, data)
    return out


def write_calibrated(xml, out, values=SO101_VALUES, native_delay=True):
    """Write a copy of a MuJoCo model file with fitted values in place, next to the original's meshes.

    The file holds the delays on MuJoCo 3.5 and newer; returns the delays it could not hold,
    as `apply_values` does. The copy is written in the folder of the
    original unless `out` names another folder, in which case mesh paths may need adjusting.

    Example:

        from actuatorid.sim import write_calibrated

        delays = write_calibrated("so101_new_calib.xml", "my_arm.xml", "my_arm.toml")
        delays                                # [0.0, ...] on MuJoCo 3.5 and newer: my_arm.xml holds them
    """
    import mujoco

    spec = mujoco.MjSpec.from_file(str(xml))
    delays = apply_values(spec, values, native_delay)
    Path(out).write_text(spec.to_xml())
    return delays


SO101_ACCELERATION = 39.0  # rad/s^2, measured on the SO-101; the same with the Acceleration register at 0 or 254


def describe_acceleration(limits):
    """"none", "40", or one per joint: "40/none/none".

    Example:

        >>> from actuatorid.sim import describe_acceleration
        >>> describe_acceleration([40.0] * 6)
        '40'
        >>> describe_acceleration([40.0, float("inf")])
        '40/none'
    """
    words = [f"{a:g}" if np.isfinite(a) else "none" for a in limits]
    return words[0] if len(set(words)) == 1 else "/".join(words)


def acceleration_limits(values):
    """The limit of every joint in a file of fitted values, for `FirmwareRamp`: inf where the fit found none.

    Example:

        from actuatorid.sim import acceleration_limits

        acceleration_limits("library:sts3215-follower")   # array([40, 40, 40, 40, 40, 40])
        acceleration_limits("so101_old_fit.toml")         # array([inf, inf, ...]) for a fit without a limit
    """
    return np.array([joint.get("acceleration", np.inf) for joint in load_values(values).values()])


class FirmwareRamp:
    """The goal an SO-101 servo really tracks: commands ramped at its acceleration limit.

    The firmware moves toward each command as fast as it can while still able to stop on
    it, never accelerating faster than `acceleration` (rad/s^2): about 39 on the SO-101
    (SO101_ACCELERATION, or one value per joint, inf for none), measured, and the same with the Acceleration register at 0 or 254. On the
    SO-101 this cuts the error on held-out step moves by a third. Fit and simulate with it:

        ramp = FirmwareRamp(SO101_ACCELERATION, start=data.qpos[joints], timestep=model.opt.timestep)
        while running:
            data.ctrl[:] = ramp(action)          # once per simulation step
            mujoco.mj_step(model, data)

    Example:

        >>> import numpy as np
        >>> from actuatorid.sim import FirmwareRamp
        >>> ramp = FirmwareRamp(40.0, start=np.zeros(2), timestep=0.002)
        >>> ramp(np.array([1.0, -1.0]))
        array([ 0.00016, -0.00016])
        >>> ramp(np.array([1.0, -1.0]))
        array([ 0.00048, -0.00048])
    """

    def __init__(self, acceleration, start, timestep):
        self.acceleration = np.broadcast_to(np.asarray(acceleration, dtype=float), np.shape(start)).copy()
        self.goal, self.speed, self.timestep = np.array(start, dtype=float), np.zeros(np.shape(start)), timestep

    def __call__(self, command):
        a, h = self.acceleration, self.timestep
        command, limited = np.asarray(command, dtype=float), np.isfinite(a)
        a = np.where(limited, a, 1.0)  # a joint without a limit takes its command as it is, below
        gap = command - self.goal
        # no faster than closes the gap in one step, so it settles instead of chattering
        wanted = np.sign(gap) * np.minimum(np.sqrt(2 * a * np.abs(gap)), np.abs(gap) / h)
        self.speed += np.clip(wanted - self.speed, -a * h, a * h)
        self.goal = np.where(limited, self.goal + self.speed * h, command)
        return self.goal.copy()


def load_firmware_values(values):
    """Registers and motor values of a firmware-model values file, without Julia: a dict with `names`,
    `joints` (one dict of FirmwareServo values per joint) and `registers` (lists, as `fit_firmware` returns).
    Also takes what `actuatorid.load_firmware` or `fit_firmware` returns.

    Example:

        from actuatorid.sim import load_firmware_values

        fitted = load_firmware_values("my_arm.toml")
        fitted["registers"]["P"], fitted["joints"][0]["tau"]
    """
    if isinstance(values, dict):
        joints = values["joints"]
        registers = values.get("registers")
        if registers is None:
            raise ValueError("the firmware values need their registers")
        return {"names": [j["name"] for j in joints], "joints": [dict(j.get("values", j)) for j in joints], "registers": registers}
    with open(values, "rb") as file:
        data = tomllib.load(file)
    if data.get("model") != "firmware":
        raise ValueError(f"{values} holds no firmware-model values (model = \"firmware\"); use calibrated_model for the default model")
    registers = data.get("registers", {})
    for key in ("P", "D", "bias", "dead_cw", "dead_ccw", "torque_limit", "acceleration"):
        if len(registers.get(key, [])) != len(data["joint"]):
            raise ValueError(f"{values}: [registers] needs one {key} per joint")
    return {"names": [j["name"] for j in data["joint"]], "joints": [{k: v for k, v in j.items() if k != "name"} for j in data["joint"]],
            "registers": registers}


FIRMWARE_TICK = 0.001  # s: the STS3215 position loop runs at 1 kHz


class FirmwareController:
    """The firmware-emulating servo model in a MuJoCo step loop: the STS3215's own 1 kHz position loop,
    as `actuatorid.simulate_firmware` runs it, turning position targets into motor torques.
    Make it with `firmware_controller`, which has the details.
    """

    def __init__(self, model, values, names=None):
        import mujoco

        fitted = load_firmware_values(values)
        names = list(fitted["names"] if names is None else names)
        index = [fitted["names"].index(name) for name in names]
        h = model.opt.timestep
        self.steps_per_tick = round(FIRMWARE_TICK / h)
        if self.steps_per_tick < 1 or abs(self.steps_per_tick * h - FIRMWARE_TICK) > 1e-9:
            raise ValueError(f"the firmware model ticks at 1 kHz: set the MuJoCo timestep to 1 ms or 1 ms divided by a whole number, not {h} s")
        if any(fitted["registers"].get("I", [0])):
            raise ValueError("register I must be 0: the firmware model has no integral term")
        self.address, self.motor = motors(model, names)
        self.dof = [model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)] for name in names]
        reg = fitted["registers"]
        pick = lambda key, kind=int: np.array([kind(reg[key][i]) for i in index])  # noqa: E731
        self.P, self.D, self.bias = pick("P"), pick("D"), pick("bias")
        self.dead_cw, self.dead_ccw, self.torque_limit = pick("dead_cw"), pick("dead_ccw"), pick("torque_limit")
        self.acceleration = pick("acceleration", float)
        self.d_period, self.counts = int(reg.get("d_period", 10)), float(reg.get("counts", 4096 / (2 * math.pi)))
        joint = lambda key: np.array([float(fitted["joints"][i][key]) for i in index])  # noqa: E731
        self.tau, self.kemf, self.limit, delay = joint("tau"), joint("kemf"), joint("limit"), joint("delay")
        ticks = delay / FIRMWARE_TICK
        self.whole = np.floor(ticks + 1e-9).astype(int)
        self.part = np.where(ticks - self.whole < 1e-9, 0.0, ticks - self.whole)
        self.history = np.zeros((int(self.whole.max(initial=0)) + 2, len(names)))
        for k, (dof, motor) in enumerate(zip(self.dof, self.motor)):
            # the motor drives the joint directly; MuJoCo integrates damping and kemf implicitly as joint damping
            model.dof_armature[dof], model.dof_damping[dof] = joint("armature")[k], joint("damping")[k] + self.kemf[k]
            model.dof_frictionloss[dof] = joint("friction")[k]
            model.actuator_dyntype[motor], model.actuator_gaintype[motor] = mujoco.mjtDyn.mjDYN_NONE, mujoco.mjtGain.mjGAIN_FIXED
            model.actuator_biastype[motor] = mujoco.mjtBias.mjBIAS_NONE
            model.actuator_gainprm[motor] = 0.0
            model.actuator_gainprm[motor, 0] = 1.0
            model.actuator_biasprm[motor] = 0.0
            model.actuator_gear[motor] = [1, 0, 0, 0, 0, 0]
            model.actuator_ctrllimited[motor] = model.actuator_forcelimited[motor] = 0
            if hasattr(model, "actuator_delay"):
                model.actuator_delay[motor] = 0.0  # the values carry their own delay
        self.duty = np.zeros(len(names))
        self.torque = np.zeros(len(names))
        self.started = False

    def reset(self, data):
        """Start over from the joints' current angles. Call after every reset of `data`."""
        self.goal = np.array(data.qpos[self.address], dtype=float)
        self.speed = np.zeros_like(self.goal)
        self.last, self.change = np.zeros_like(self.goal), np.zeros_like(self.goal)
        self.ticks, self.steps, self.started = 0, 0, True
        self.fresh = True

    def tick(self, target, position, velocity):
        """One 1 kHz tick of the loop: the motor torque of every joint, N m, for targets and the measured state."""
        h, target = FIRMWARE_TICK, np.asarray(target, dtype=float)
        # the acceleration ramp: this tick uses the goal reached so far, then moves it toward the target
        a, limited = self.acceleration, np.isfinite(self.acceleration)
        ramped = np.where(limited, self.goal, target)
        a = np.where(limited, a, 1.0)
        gap = target - self.goal
        wanted = np.sign(gap) * np.minimum(np.sqrt(2 * a * np.abs(gap)), np.abs(gap) / h)
        self.speed = np.where(limited, self.speed + np.clip(wanted - self.speed, -a * h, a * h), 0.0)
        self.goal = np.where(limited, self.goal + self.speed * h, self.goal)
        # the delay, interpolated between ticks; before the first tick the goal is the first one
        n, cols = len(self.history), np.arange(len(ramped))
        if self.fresh:
            self.history[:] = ramped
        self.history[self.ticks % n] = ramped
        recent = self.history[(self.ticks + n - self.whole) % n, cols]
        w = 1.0 - self.part
        delayed = np.where(self.part > 0, (1.0 - w) * self.history[(self.ticks + n - self.whole - 1) % n, cols] + w * recent, recent)
        # the loop, in whole encoder counts (np.rint rounds half to even, as Julia's round)
        raw = np.rint(delayed * self.counts) - np.rint(np.asarray(position, dtype=float) * self.counts)
        e = raw - np.clip(raw, -self.dead_ccw, self.dead_cw)
        if self.fresh:
            self.last = e.copy()
        if self.ticks % self.d_period == 0:
            self.change, self.last = e - self.last, e
        out = self.P * e / 4 + self.D * self.change / 8
        out = np.clip(out + self.bias * np.sign(out), -self.torque_limit, self.torque_limit)
        self.duty = out / 1000
        self.torque = np.clip(self.tau * self.duty - self.kemf * np.asarray(velocity, dtype=float), -self.limit, self.limit)
        self.ticks, self.fresh = self.ticks + 1, False
        return self.torque

    def __call__(self, data, targets):
        """Set the motors' `data.ctrl` for position `targets` (rad, one per joint); call before every mj_step."""
        if not self.started:
            self.reset(data)
        if self.steps % self.steps_per_tick == 0:
            velocity = data.qvel[self.dof]
            torque = self.tick(targets, data.qpos[self.address], velocity)
            data.ctrl[self.motor] = torque + self.kemf * velocity  # the joint damping holds kemf
        self.steps += 1


def firmware_controller(model, values, names=None):
    """Run the firmware-emulating servo model in MuJoCo, for training and running policies on it.

    `values` is a firmware-model values file (`actuatorid-calibrate --actuator firmware`,
    `save_firmware`) or what `load_firmware` returns; `names` the joints to drive (default: the
    file's). Each of those joints needs a MuJoCo joint and an actuator of the same name; the actuator
    is turned into a torque motor in `model`, and the joint gets the fitted armature, damping (plus
    kemf, which MuJoCo then integrates implicitly) and friction loss. The model timestep must be
    1 ms or 1 ms divided by a whole number. Plain numpy: no Julia.

    The returned controller, called with the data and the position targets before every mj_step,
    runs the STS3215 loop at its 1 kHz tick as `simulate_firmware` does: acceleration ramp, delay,
    whole encoder counts, dead zone, P*e/4 + D*de/8 with de refreshed every d_period ticks,
    start-force bias, torque limit, then motor torque clamp(tau*duty - kemf*v, +-limit) at the
    nominal voltage. Targets are held between calls, as a servo holds its goal. `control.duty` is
    the last drive (-1 to 1). Call `control.reset(data)` after each reset of `data`.

    Damping and friction are MuJoCo's (simulate_firmware smooths Coulomb friction with tanh), and its
    own rigid-body dynamics replace simulate_firmware's, so the two agree to rounding only where
    those match; see python/test_firmware_sim.py.

    Example:

        import mujoco
        from actuatorid.sim import firmware_controller

        model = mujoco.MjModel.from_xml_path("so101_new_calib.xml")
        model.opt.timestep = 0.001
        data = mujoco.MjData(model)
        control = firmware_controller(model, "my_arm.toml")
        for _ in range(1000):                 # in a gym env: inside step(), once per physics step
            control(data, action)             # targets in the file's joint order, rad
            mujoco.mj_step(model, data)
    """
    return FirmwareController(model, values, names)


class DelayedCommands:
    """Hold back each actuator's command by its fitted delay.

    For MJX, which ignores MuJoCo's actuator delay, for MuJoCo older than 3.5, and for
    delays that change per episode. The same few lines work on JAX arrays with a ring buffer. A real servo reacts 10 to 35 ms after a command is sent. Without the delay a simulation is several mrad further from the real arm,
    and a policy trained in it never meets the lag it will have on the robot.

        delayed = DelayedCommands(delays, model.opt.timestep)
        while running:
            data.ctrl[:] = delayed(action)       # once per simulation step
            mujoco.mj_step(model, data)

    Call `reset()` when the simulation is reset. Until a command is old enough, the
    first command given is used.

    Example:

        >>> import numpy as np
        >>> from actuatorid.sim import DelayedCommands
        >>> delayed = DelayedCommands([0.004, 0.0], 0.002)   # two steps, and none
        >>> delayed(np.array([1.0, 1.0]))
        array([1., 1.])
        >>> delayed(np.array([2.0, 2.0]))
        array([1., 2.])
        >>> delayed(np.array([3.0, 3.0]))
        array([1., 3.])
    """

    def __init__(self, delays, timestep):
        # rounded up to whole steps, as MuJoCo's own delay does
        self.steps = [max(0, math.ceil(delay / timestep - 1e-9)) for delay in delays]
        self.history = []

    def reset(self):
        self.history = []

    def __call__(self, command):
        self.history.append(np.array(command, dtype=float))
        del self.history[: -(max(self.steps, default=0) + 1)]
        return np.array([self.history[max(len(self.history) - 1 - steps, 0)][i] for i, steps in enumerate(self.steps)])


class LoadDependentGain:
    """Position gain that falls with the gravity torque on each joint, applied every step.

    For values fitted with `kp_load` (see `JointServo` in Julia): the gain in use is
    `kp * exp(-kp_load * |gravity torque|)`, the gravity torque taken at the current pose
    with the arm at rest. MuJoCo's position actuator has one fixed gain, so call this
    before each `mj_step`; it rewrites `actuator_gainprm` and `actuator_biasprm` in place.

        gain = LoadDependentGain(model, "values.toml")
        while running:
            gain(model, data)
            data.ctrl[:] = delayed(action)
            mujoco.mj_step(model, data)

    Joints without `kp_load` (or with zero) are left alone. A payload has to be in the
    model for its weight to count.

    Example:

        from actuatorid.sim import LoadDependentGain

        gain = LoadDependentGain(model, "my_arm.toml")
        torque = gain(model, data)            # gravity torque on each joint, N m; gains updated in place
    """

    def __init__(self, model, values=SO101_VALUES):
        import mujoco

        table = load_values(values) if isinstance(values, (str, Path)) else values
        self.motors = []  # (actuator, dof, kp, kp_load)
        for i in range(model.nu):
            if model.actuator_trntype[i] != mujoco.mjtTrn.mjTRN_JOINT:
                continue
            joint = model.actuator_trnid[i, 0]
            row = table.get(model.joint(joint).name)
            if row is not None and row.get("kp_load", 0.0):
                self.motors.append((i, model.jnt_dofadr[joint], row["kp"], row["kp_load"]))
        self.scratch = mujoco.MjData(model)
        self.torque = np.zeros(model.nv)

    def gravity(self, model, data):
        """Gravity torque on every degree of freedom at the pose of `data`, arm at rest."""
        import mujoco

        s = self.scratch
        s.qpos[:] = data.qpos
        s.qvel[:] = 0.0
        mujoco.mj_kinematics(model, s)
        mujoco.mj_comPos(model, s)
        mujoco.mj_comVel(model, s)
        mujoco.mj_rne(model, s, 0, self.torque)
        return self.torque

    def __call__(self, model, data):
        if not self.motors:
            return
        torque = self.gravity(model, data)
        for actuator, dof, kp, kp_load in self.motors:
            gain = kp * np.exp(-kp_load * abs(torque[dof]))
            model.actuator_gainprm[actuator, 0] = gain
            model.actuator_biasprm[actuator, 1] = -gain


class Servos:
    """Fitted servos on any MuJoCo model, in your own step loop: values, delay, firmware ramp and load-dependent gain.

    `values` is a values file, preset or library name, or a dict like `load_values` returns (one
    draw of `export.sample` too); `names` the joints to drive (default: every joint of `values`
    the model has, in model order). Each needs a position actuator on the joint of that name.
    The values go into `model` in place (`export.set_values`); a delay the model's actuator
    `delay` buffer cannot hold is applied here with `DelayedCommands`, a fitted `acceleration`
    with `FirmwareRamp`, and `kp_load` with `LoadDependentGain`. For a firmware-model fit use
    `firmware_controller` instead.

        servos = Servos(model, "my_arm.toml")
        servos.reset(data)                       # after every reset: holds the current pose
        while running:
            servos(data, action)                 # targets, rad, in servos.names order
            mujoco.mj_step(model, data)

    `servos.reset(data, values=sample(ranges, rng))` puts a new draw in at a reset, for domain
    randomization.

    Example:

        >>> import mujoco, numpy as np
        >>> from actuatorid.sim import Servos
        >>> model = mujoco.MjModel.from_xml_string('''<mujoco><option timestep="0.002"/><worldbody><body>
        ...   <joint name="elbow" axis="0 1 0"/><geom size="0.02 0.1" type="capsule" mass="0.2"/></body></worldbody>
        ...   <actuator><position joint="elbow" kp="1"/></actuator></mujoco>''')
        >>> data = mujoco.MjData(model)
        >>> values = {"elbow": {"kp": 20.0, "kv": 1.0, "damping": 0.2, "friction": 0.05, "limit": 1.0, "armature": 0.02,
        ...                     "delay": 0.01, "acceleration": 40.0}}
        >>> servos = Servos(model, values)
        >>> servos.names, float(model.actuator_gainprm[0, 0]), servos.delays     # delay: this model has no delay buffer
        (['elbow'], 20.0, [0.01])
        >>> servos.reset(data)
        >>> for _ in range(500):
        ...     servos(data, [0.5])
        ...     mujoco.mj_step(model, data)
        >>> bool(abs(data.qpos[0] - 0.5) < 0.05)                          # there after 1 s
        True
    """

    def __init__(self, model, values=SO101_VALUES, names=None):
        import mujoco

        self.model = model
        table = load_values(values) if isinstance(values, (str, Path)) else values
        if names is None:
            ids = [(mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n), n) for n in table]
            names = [n for j, n in sorted(ids) if j >= 0]
        if not names:
            raise ValueError(f"no joint of the values ({', '.join(table)}) is in the model")
        self.names = list(names)
        self.address, self.motor = motors(model, self.names)
        self._set(table)
        self.started = False

    def _set(self, table):
        from .export import set_values

        missing = [n for n in self.names if n not in table]
        if missing:
            raise ValueError(f"no values for {', '.join(missing)}")
        delays = set_values(self.model, {n: table[n] for n in self.names})
        self.delays = [delays[m] for m in self.motor]
        self.acceleration = np.array([table[n].get("acceleration", np.inf) for n in self.names], dtype=float)
        self.gain = LoadDependentGain(self.model, {n: table[n] for n in self.names})

    def reset(self, data, start=None, values=None):
        """Start over from `start` (default: the joints' current angles), with new `values` if given. Call after every reset."""
        if values is not None:
            self._set(load_values(values) if isinstance(values, (str, Path)) else values)
        start = np.array(data.qpos[self.address] if start is None else start, dtype=float)
        self.ramp = FirmwareRamp(self.acceleration, start, self.model.opt.timestep)
        self.delayed = DelayedCommands(self.delays, self.model.opt.timestep)
        self.delayed(start)  # the command held before the reset, as prime does for MuJoCo's own delay
        data.ctrl[self.motor] = start
        prime(self.model, data)
        self.started = True

    def __call__(self, data, targets):
        """Set `data.ctrl` of the driven actuators from position `targets` (rad, `names` order); call before every mj_step."""
        if not self.started:
            self.reset(data)
        self.gain(self.model, data)
        data.ctrl[self.motor] = self.delayed(self.ramp(np.asarray(targets, dtype=float)))


if __name__ == "__main__":
    if len(sys.argv) not in (3, 4):
        sys.exit("usage: python -m actuatorid.sim model.xml out.xml [values.toml]")
    found = write_calibrated(sys.argv[1], sys.argv[2], *sys.argv[3:])
    if any(found):
        print(f"wrote {sys.argv[2]}; this MuJoCo has no actuator delay, so apply these to the commands, in actuator order (s): {[round(d, 4) for d in found]}")
    else:
        print(f"wrote {sys.argv[2]}, command delays included (MuJoCo 3.5 or newer)")
