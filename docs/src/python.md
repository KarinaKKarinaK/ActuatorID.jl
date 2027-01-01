# Python API

Generated from the docstrings by `docs/make_python_api.py`. Install with
`pip install actuatorid`. Examples with `>>>` are checked with doctest; the others need
a model file, a dataset, an arm or Julia.

## `actuatorid.sim`

Fitted values in MuJoCo, no Julia needed.

### `actuatorid.sim.presets`

```python
def presets()
```

Names of the shipped presets: other people's arms, fitted on their public LeRobot datasets.

Example:

    >>> from actuatorid.sim import presets
    >>> presets()[:2]
    ['so100_svla_pickplace', 'so101_decisionfacts']

### `actuatorid.sim.load_values`

```python
def load_values(values=SO101_VALUES)
```

Fitted values per joint name, from a file written by `actuatorid-lerobot` or `save_servos`,
or from a preset name such as "so101\_rebeldot" (see `presets()`), or from a library entry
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

### `actuatorid.sim.save_values`

```python
def save_values(joints, path)
```

Write `fit_arm(...)["joints"]` to a file that `load_values` and `calibrated_model` read.

Example:

    >>> import os, tempfile
    >>> from actuatorid.sim import load_values, save_values
    >>> path = os.path.join(tempfile.mkdtemp(), "my_arm.toml")
    >>> save_values([{"name": "shoulder_pan", "values": {"kp": 395.7, "delay": 0.028}}], path)
    >>> load_values(path)
    {'shoulder_pan': {'name': 'shoulder_pan', 'kp': 395.7, 'delay': 0.028}}

### `actuatorid.sim.apply_values`

```python
def apply_values(spec, values=SO101_VALUES, native_delay=True)
```

Put fitted values into a `mujoco.MjSpec` whose joints and position actuators have the joint names.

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

### `actuatorid.sim.calibrated_model`

```python
def calibrated_model(xml, values=SO101_VALUES, native_delay=True)
```

Load a MuJoCo model with fitted values in place. Returns the `MjModel` and the delays
still to apply with `DelayedCommands` (zeros on MuJoCo 3.5 and newer, see `apply_values`;
pass `native_delay=False` for MJX).

Example:

    from actuatorid.sim import calibrated_model

    model, delays = calibrated_model("so101_new_calib.xml")                  # a real SO-101
    model, delays = calibrated_model("so101_new_calib.xml", "my_arm.toml")   # your own fit
    delays                                # [0.0, 0.0, 0.0, 0.0, 0.0, 0.0] on MuJoCo 3.5 and newer

### `actuatorid.sim.prime`

```python
def prime(model, data, ctrl=None)
```

Fill each actuator's delay buffer with its current command (or `ctrl`). Call after every reset.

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

### `actuatorid.sim.motors`

```python
def motors(model, names)
```

The qpos address and the position actuator of each joint in `names`, in that order.
Raises ValueError naming a joint the model lacks or that no actuator drives.

Example:

    from actuatorid.sim import motors

    address, motor = motors(model, ["shoulder_pan", "elbow_flex"])
    data.qpos[address]                    # the angles of those two joints
    data.ctrl[motor] = target             # their commands

### `actuatorid.sim.replay`

```python
def replay(model, names, t, commands, angles0)
```

Joint angles at the times `t` of a compiled MuJoCo model run as it is, from `angles0` at rest.

Each joint's actuator gets the latest command of `commands` (one column per name in
`names`). The model keeps its own timestep, integrator, contacts, control ranges and
actuator delay, whose buffer is primed with the first command. For scoring a stock
model on a log, as `actuatorid-calibrate --compare model.xml` does.

Example:

    from actuatorid.sim import replay

    model = mujoco.MjModel.from_xml_path("so101_new_calib.xml")
    angles = replay(model, names, log["t"], log["commands"], log["angles"][0])
    angles.shape                          # (len(log["t"]), len(names)), rad

### `actuatorid.sim.write_calibrated`

```python
def write_calibrated(xml, out, values=SO101_VALUES, native_delay=True)
```

Write a copy of a MuJoCo model file with fitted values in place, next to the original's meshes.

The file holds the delays on MuJoCo 3.5 and newer; returns the delays it could not hold,
as `apply_values` does. The copy is written in the folder of the
original unless `out` names another folder, in which case mesh paths may need adjusting.

Example:

    from actuatorid.sim import write_calibrated

    delays = write_calibrated("so101_new_calib.xml", "my_arm.xml", "my_arm.toml")
    delays                                # [0.0, ...] on MuJoCo 3.5 and newer: my_arm.xml holds them

### `actuatorid.sim.describe_acceleration`

```python
def describe_acceleration(limits)
```

"none", "40", or one per joint: "40/none/none".

Example:

    >>> from actuatorid.sim import describe_acceleration
    >>> describe_acceleration([40.0] * 6)
    '40'
    >>> describe_acceleration([40.0, float("inf")])
    '40/none'

### `actuatorid.sim.acceleration_limits`

```python
def acceleration_limits(values)
```

The limit of every joint in a file of fitted values, for `FirmwareRamp`: inf where the fit found none.

Example:

    from actuatorid.sim import acceleration_limits

    acceleration_limits("library:sts3215-follower")   # array([40, 40, 40, 40, 40, 40])
    acceleration_limits("so101_old_fit.toml")         # array([inf, inf, ...]) for a fit without a limit

### `actuatorid.sim.FirmwareRamp`

```python
class FirmwareRamp(acceleration, start, timestep)
```

The goal an SO-101 servo really tracks: commands ramped at its acceleration limit.

The firmware moves toward each command as fast as it can while still able to stop on
it, never accelerating faster than `acceleration` (rad/s^2): about 39 on the SO-101
(SO101\_ACCELERATION, or one value per joint, inf for none), measured, and the same with the Acceleration register at 0 or 254. On the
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

### `actuatorid.sim.load_firmware_values`

```python
def load_firmware_values(values)
```

Registers and motor values of a firmware-model values file, without Julia: a dict with `names`,
`joints` (one dict of FirmwareServo values per joint) and `registers` (lists, as `fit_firmware` returns).
Also takes what `actuatorid.load_firmware` or `fit_firmware` returns.

Example:

    from actuatorid.sim import load_firmware_values

    fitted = load_firmware_values("my_arm.toml")
    fitted["registers"]["P"], fitted["joints"][0]["tau"]

### `actuatorid.sim.FirmwareController`

```python
class FirmwareController(model, values, names=None)
```

The firmware-emulating servo model in a MuJoCo step loop: the STS3215's own 1 kHz position loop,
as `actuatorid.simulate_firmware` runs it, turning position targets into motor torques.
Make it with `firmware_controller`, which has the details.

### `actuatorid.sim.firmware_controller`

```python
def firmware_controller(model, values, names=None)
```

Run the firmware-emulating servo model in MuJoCo, for training and running policies on it.

`values` is a firmware-model values file (`actuatorid-calibrate --actuator firmware`,
`save_firmware`) or what `load_firmware` returns; `names` the joints to drive (default: the
file's). Each of those joints needs a MuJoCo joint and an actuator of the same name; the actuator
is turned into a torque motor in `model`, and the joint gets the fitted armature, damping (plus
kemf, which MuJoCo then integrates implicitly) and friction loss. The model timestep must be
1 ms or 1 ms divided by a whole number. Plain numpy: no Julia.

The returned controller, called with the data and the position targets before every mj\_step,
runs the STS3215 loop at its 1 kHz tick as `simulate_firmware` does: acceleration ramp, delay,
whole encoder counts, dead zone, P\*e/4 + D\*de/8 with de refreshed every d\_period ticks,
start-force bias, torque limit, then motor torque clamp(tau\*duty - kemf\*v, +-limit) at the
nominal voltage. Targets are held between calls, as a servo holds its goal. `control.duty` is
the last drive (-1 to 1). Call `control.reset(data)` after each reset of `data`.

Damping and friction are MuJoCo's (simulate\_firmware smooths Coulomb friction with tanh), and its
own rigid-body dynamics replace simulate\_firmware's, so the two agree to rounding only where
those match; see python/test\_firmware\_sim.py.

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

### `actuatorid.sim.DelayedCommands`

```python
class DelayedCommands(delays, timestep)
```

Hold back each actuator's command by its fitted delay.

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

### `actuatorid.sim.LoadDependentGain`

```python
class LoadDependentGain(model, values=SO101_VALUES)
```

Position gain that falls with the gravity torque on each joint, applied every step.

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

### `actuatorid.sim.Servos`

```python
class Servos(model, values=SO101_VALUES, names=None)
```

Fitted servos on any MuJoCo model, in your own step loop: values, delay, firmware ramp and load-dependent gain.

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

## `actuatorid.core`

Fitting, in Julia through juliacall. `import actuatorid` exposes `load_log`, `fit`, `simulate`, `fit_arm`, `simulate_arm`, `compensate` and the opt-in firmware model (`fit_firmware`, `simulate_firmware`, `save_firmware`, `load_firmware`); Julia starts on first use.

### `actuatorid.core.load_log`

```python
def load_log(path)
```

Read a CSV with the columns t, command and angle into a dict of arrays.

Example:

    import actuatorid

    log = actuatorid.load_log("wrist_roll.csv")
    sorted(log)                           # ['angle', 'command', 't'], numpy arrays

### `actuatorid.core.fit`

```python
def fit(logs, stiff=False, hold=True, gravity=False)
```

Fit one joint to one log or a list of logs of it.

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

### `actuatorid.core.simulate`

```python
def simulate(result, t, command, angle0=None, hold=True)
```

Angles the fitted joint would reach for the commands `command` at the times `t`.

Example:

    import actuatorid

    result = actuatorid.fit(log, stiff=True)
    angles = actuatorid.simulate(result, log["t"], log["command"])   # numpy array, like log["angle"]

### `actuatorid.core.fit_arm`

```python
def fit_arm(arm_toml, logs, start, free=None, tie_armature=True, hold=True, window=float('inf'), iterations=100, acceleration=None, tolerance=None, errors=True, separately=False, prior=0.0)
```

Fit the actuators of a whole arm, all joints moving at once.

`arm_toml` describes the links (as `validation/mujoco_arm.py` writes it from a
MuJoCo model). Each log is a dict with `t` and the arrays `commands` and `angles`,
one row per sample and one column per joint, in radians as the model measures
them. `start` is one dict per joint with the starting values of `kp`, `kv`,
`damping`, `friction`, `limit`, `delay` and `armature` (and optionally `kp_load`);
`free` names the values to fit (default: all but `kp_load`, the load-dependent gain). `window`, in seconds, cuts longer logs into pieces that are
fitted in parallel: use about 10 for teleoperated episodes. `acceleration` (rad/s^2, one
number or one per joint) puts the servos' acceleration limit in front of the motors
(SO101\_ACCELERATION on the SO-101); "fit" chooses it on these logs, per joint if the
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

### `actuatorid.core.simulate_arm`

```python
def simulate_arm(arm_toml, joints, t, commands, angles0=None, hold=True, acceleration=None)
```

Angles of all joints for the given commands. `joints` is `fit_arm(...)["joints"]`, or one dict of values per joint.

Example:

    import actuatorid

    angles = actuatorid.simulate_arm("arm.toml", result["joints"], log["t"], log["commands"])
    angles.shape                          # (len(log["t"]), joints), rad

### `actuatorid.core.registers_dict`

```python
def registers_dict(registers)
```

A Julia FirmwareRegisters as a dict of lists, the form `fit_firmware` returns and takes.

Example:

    import actuatorid

    registers_dict(actuatorid.core._registers_arg(None))["P"]   # [16, 32, 32, 16, 16, 16]

### `actuatorid.core.fit_firmware`

```python
def fit_firmware(arm_toml, logs, start, registers=None, window=10.0, iterations=40, tolerance=0.0001)
```

Fit the firmware-emulating model of a Feetech STS3215 arm: the servo's own position loop, with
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

### `actuatorid.core.simulate_firmware`

```python
def simulate_firmware(arm_toml, joints, t, commands, angles0=None, registers=None, volts=None)
```

Angles of all joints with the firmware model. `joints` is `fit_firmware(...)["joints"]` or `load_firmware(...)["joints"]`;
`registers` as for `fit_firmware` (a dict from it works); `volts` the measured supply voltage, one column per joint.

Example:

    import actuatorid

    fitted = actuatorid.load_firmware("my_arm.toml")
    angles = actuatorid.simulate_firmware("so101.toml", fitted["joints"], log["t"], log["commands"], registers=fitted["registers"])

### `actuatorid.core.save_firmware`

```python
def save_firmware(result, path)
```

Write a `fit_firmware` result (joints and registers) to a TOML file that `load_firmware` reads.

Example:

    import actuatorid

    actuatorid.save_firmware(result, "my_arm.toml")   # model = "firmware", [registers], [[joint]]

### `actuatorid.core.load_firmware`

```python
def load_firmware(path)
```

Joints and registers from a file written by `save_firmware`, in the form `fit_firmware` returns.

Example:

    import actuatorid

    fitted = actuatorid.load_firmware("my_arm.toml")
    fitted["registers"]["P"], fitted["joints"][0]["values"]["tau"]

### `actuatorid.core.compensate`

```python
def compensate(arm_toml, joints, t, path, acceleration=None, lower=None, upper=None, margin=0.2, knot=0.04, horizon=0.8, smoothness=1e-06, iterations=30)
```

Feedforward compensation: the commands that make the simulated arm follow `path` (rad, one row per sample of `t`,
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

## `actuatorid.export`

Isaac Lab, mjlab and Genesis configs and randomization ranges. Command line: `actuatorid-export`.

### `actuatorid.export.isaaclab`

```python
def isaaclab(values=SO101_VALUES, dt=0.005, ranges=None, kind='delayed_pd', vin=7.4, kp_fw=32, acceleration=None)
```

Python source of Isaac Lab 3.x actuator configs, one per joint.

`kind` picks the actuator:

- "delayed\_pd", `DelayedPDActuatorCfg`: Isaac Lab computes the PD torque
  stiffness \* (target - q) + damping \* (target velocity - v) and clips it at
  `actuator_effort_limit`, so `kp`, `kv` and `limit` carry over.
- "delayed\_implicit", `DelayedImplicitActuatorCfg`: the solver runs the PD law, as
  MuJoCo's position actuator does. Its torque limit is `joint_effort_limit`, since an
  implicit actuator does not clip with `actuator_effort_limit`.
- "bam", `BamActuatorCfg` (Newton's MJWarp solver, `use_newton_actuators=True`): a
  voltage-driven DC motor. Duty is kp\_fw \* error\_gain \* error, at most 1, and the
  torque kt \* (duty \* vin - kt \* v) / R. The fitted values give kt = kv \* vin / limit,
  R = kt^2 / kv and error\_gain = kp \* R / (kt \* vin \* kp\_fw), so the gain, the
  velocity damping and the stall torque match. This is an equivalent motor: only
  kt / R and kt^2 / R shape the motion, so kt and R alone need not be the real
  motor's. Unlike the others, its torque limit falls with speed. `vin` is the supply voltage, `kp_fw` the servo's P setting.

In all of them the joint's own damping and Coulomb friction become `viscous_friction`
and `friction` (BAM: `friction_viscous`, `friction_base`). The delay is rounded to
physics steps of `dt` seconds; with `ranges` it is drawn per environment between the
smallest and largest one.

Isaac Lab has no firmware ramp. With `acceleration` (rad/s^2, one value or one per
joint; default: the values file's) the file also defines `ACCELERATION` and a torch
`FirmwareRamp`: pass the targets through it in an action term's `apply_actions`, which
runs once per physics step, with `timestep` = sim.dt.

Example:

    from actuatorid.export import isaaclab

    print(isaaclab(dt=0.005))
    # from isaaclab.actuators import DelayedPDActuatorCfg
    #
    # ACTUATORS = {
    #     "shoulder_pan": DelayedPDActuatorCfg(
    #         joint_names_expr=["shoulder_pan"],
    #         stiffness=395.681,
    #         damping=21.8636,
    #         ...

### `actuatorid.export.mjlab`

```python
def mjlab(values=SO101_VALUES, dt=0.005, ranges=None)
```

Python source of mjlab actuator configs, one `BuiltinPositionActuatorCfg` per joint.

mjlab builds MuJoCo position actuators from them, so every value carries over as in
`sim.apply_values`: `kp`, `kv` and `limit` as stiffness, damping and effort limit, the
joint's damping and friction as `viscous_damping` and `frictionloss`. The delay goes
into mjlab's own command delay, in physics steps of `dt` seconds (mjlab samples a lag
from the span each step); with `ranges` the span covers the smallest to largest delay.

Example:

    from actuatorid.export import mjlab

    print(mjlab("my_arm.toml", dt=0.005))
    # from mjlab.actuator import BuiltinPositionActuatorCfg
    #
    # ACTUATORS = (
    #     BuiltinPositionActuatorCfg(
    #         target_names_expr=("shoulder_pan",),
    #         ...

### `actuatorid.export.genesis`

```python
def genesis(values=SO101_VALUES, dt=0.005, acceleration=None)
```

Python source that puts fitted values into a built Genesis rigid entity, and filters its commands.

Genesis' position control is an explicit PD law, computed each substep from the target
set by `control_dofs_position`: kp \* (target - q) - kv \* v, clipped to the force range.
So `kp`, `kv` and `limit` go to `set_dofs_kp`, `set_dofs_kv` and `set_dofs_force_range`,
the joint's damping and friction to `set_dofs_damping` and `set_dofs_frictionloss`, the
armature to `set_dofs_armature`. Genesis has no actuator delay: `Commands` holds each
joint's command back by its delay, rounded to steps of `dt` (one `scene.step()`, set
with `gs.options.SimOptions(dt=dt)`), and with `acceleration` (rad/s^2, one value or
one per joint; default: the values file's) ramps it as the servo firmware does.

Example:

    from actuatorid.export import genesis

    print(genesis("my_arm.toml", dt=0.005))
    # import torch
    #
    # JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
    # KP = [395.681, 41.832, 34.1135, 17.0831, 371.02, 344.853]  # set_dofs_kp, N m/rad
    # ...

### `actuatorid.export.ranges_from`

```python
def ranges_from(files, margin=0.0)
```

Per joint and value, the smallest and largest of several fits, widened by `margin` times the middle.

Use fits that differ in the way the arms you train for will differ: other loads,
other days, other arms. One fit gives no range at all.

Example:

    from actuatorid.export import ranges_from

    ranges = ranges_from(["monday.toml", "friday.toml"], margin=0.1)
    ranges["shoulder_pan"]["kp"]          # (low, high), widened by 10% of the middle

### `actuatorid.export.save_ranges`

```python
def save_ranges(ranges, path)
```

Write ranges from `ranges_from` to a TOML file, one `[[joint]]` table each, that `load_ranges` reads.

Example:

    from actuatorid.export import ranges_from, save_ranges

    save_ranges(ranges_from(["monday.toml", "friday.toml"]), "my_arm_ranges.toml")

### `actuatorid.export.load_ranges`

```python
def load_ranges(path=SO101_RANGES)
```

Ranges per joint and value from a file written by `save_ranges`; the default is the SO-101's.

Example:

    >>> from actuatorid.export import load_ranges
    >>> load_ranges()["shoulder_pan"]["kp"]
    (56.325, 395.681)

### `actuatorid.export.sample`

```python
def sample(ranges, rng=None)
```

One set of values drawn uniformly from `ranges`, for `set_values` or `apply_values`.

Example:

    >>> import numpy as np
    >>> from actuatorid.export import load_ranges, sample
    >>> values = sample(load_ranges(), np.random.default_rng(0))
    >>> sorted(values["shoulder_pan"])
    ['armature', 'damping', 'delay', 'friction', 'kp', 'kv', 'limit']

### `actuatorid.export.set_values`

```python
def set_values(model, values)
```

Put values into a compiled `MjModel` in place, cheap enough for every reset.

Same fields as `sim.apply_values`, which works on a spec before compiling. The delay
goes into MuJoCo's actuator delay when the model was compiled with a buffer long enough
for it (from `apply_values` with the largest delay you will draw); call `sim.prime`
after the reset. Returns the delay each actuator still needs from `DelayedCommands`.

Example:

    from actuatorid.export import load_ranges, sample, set_values

    ranges = load_ranges()
    mujoco.mj_resetData(model, data)
    delays = set_values(model, sample(ranges))   # new values each episode
    prime(model, data)

### `actuatorid.export.main`

```python
def main()
```

Command line entry point of `actuatorid-export`: write Isaac Lab, mjlab or Genesis configs. Run with `--help` for every option.

Example:

    actuatorid-export isaaclab my_arm.toml --dt 0.005 --acceleration 40 > my_arm_actuators.py

## `actuatorid.lerobot`

LeRobot datasets and calibration files. Command line: `actuatorid-lerobot`.

### `actuatorid.lerobot.calibration_dir`

```python
def calibration_dir()
```

LeRobot's calibration folder: \$HF\_LEROBOT\_CALIBRATION, else \$HF\_LEROBOT\_HOME/calibration,
else \$HF\_HOME/lerobot/calibration, by default ~/.cache/huggingface/lerobot/calibration.

Example:

    from actuatorid.lerobot import calibration_dir

    calibration_dir()                     # Path('~/.cache/huggingface/lerobot/calibration'), expanded

### `actuatorid.lerobot.calibration_file`

```python
def calibration_file(robot_type, robot_id, folder=None)
```

The JSON LeRobot wrote for `--robot.type=robot_type --robot.id=robot_id`. `folder` is
LeRobot's `--robot.calibration_dir` when that was given, else the default folder is searched.

Example:

    from actuatorid.lerobot import calibration_file

    calibration_file("so101_follower", "my_arm")
    # <calibration_dir()>/robots/so_follower/my_arm.json, or robots/so101_follower/my_arm.json

### `actuatorid.lerobot.read_calibration`

```python
def read_calibration(path, names)
```

{joint: {id, drive\_mode, homing\_offset, range\_min, range\_max}} from a LeRobot calibration
JSON, for the joints `names`, in that order. Raw counts, as LeRobot writes them to the servos.

Example:

    from actuatorid.lerobot import calibration_file, read_calibration

    calibration = read_calibration(calibration_file("so101_follower", "my_arm"), ["shoulder_pan"])
    # {'shoulder_pan': {'id': 1, 'drive_mode': 0, 'homing_offset': 0, 'range_min': 1000, 'range_max': 3048}}

### `actuatorid.lerobot.range_degrees`

```python
def range_degrees(calibration)
```

Calibrated range of each joint in degrees, for `--range-deg` with LeRobot files.

Example:

    >>> from actuatorid.lerobot import range_degrees
    >>> range_degrees({"shoulder_pan": {"range_min": 1000, "range_max": 3048}})
    [180.0]

### `actuatorid.lerobot.episodes`

```python
def episodes(parquet, units='degrees', range_deg=None, chosen=None)
```

Logs for `fit_arm` from one parquet file: a dict with t, commands and angles in radians per episode.

Example:

    from actuatorid.lerobot import episodes

    logs = episodes("file-000.parquet", units="normalized", range_deg=[200])
    len(logs)                             # one log per episode in the file
    logs[0]["commands"].shape             # (frames, joints), rad

### `actuatorid.lerobot.check`

```python
def check(arm, values_file, logs, tolerance)
```

Replay `logs` with saved values; print each joint's error against the one at fit time.

Example:

    from actuatorid.lerobot import check, episodes

    status = check("arm.toml", "my_arm.toml", episodes("file-001.parquet"), 1.5)
    # prints a table per joint, status warn where now > 1.5 times the error at fit time
    status                                # 0 if no joint got worse, else 1

### `actuatorid.lerobot.main`

```python
def main()
```

Command line entry point of `actuatorid-lerobot`: fit an arm to a LeRobot dataset. Run with `--help` for every option.

Example:

    actuatorid-lerobot file-000.parquet --units normalized --range-deg 200 --out my_arm --model so101_new_calib.xml

## `actuatorid.calibrate`

Record, fit and write a calibrated model in one command. Command line: `actuatorid-calibrate`.

### `actuatorid.calibrate.read_logs`

```python
def read_logs(paths, names, units='degrees', range_deg=None, volts=False)
```

Logs for `fit_arm` from LeRobot parquet files and CSVs, in the order given. With `volts=True` a CSV
with a voltage\_<joint> column for every joint also gives `volts`, for `fit_firmware`.

Example:

    from actuatorid.calibrate import read_logs

    names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
    logs = read_logs(["file-000.parquet", "steps.csv"], names)
    logs[0].keys()                        # dict_keys(['t', 'commands', 'angles']), rad

### `actuatorid.calibrate.near_tie`

```python
def near_tie(finished, names, margin=NEAR_TIE)
```

A note when the two acceleration limits fitted to the end leave errors within `margin` of each other, else None.

`finished` is fit\_arm's "finished": (limit per joint, error left on the fitted logs) pairs, best first.

Example:

    >>> from actuatorid.calibrate import near_tie
    >>> inf = float("inf")
    >>> near_tie([([40.0, 40.0], 0.0050), ([inf, inf], 0.0080)], ["elbow_flex", "wrist_flex"]) is None
    True
    >>> near_tie([([40.0, 40.0], 0.0050), ([inf, inf], 0.00505)], ["elbow_flex", "wrist_flex"])[:46]
    'the acceleration limit is a near tie: after th'

### `actuatorid.calibrate.outside_range`

```python
def outside_range(model, names, angles, margin=0.05)
```

Share of the samples of each joint (columns of `angles`, rad) past the MuJoCo model's joint range by more than
`margin` rad; None for a joint the model leaves unlimited.

Example:

    from actuatorid.calibrate import outside_range

    model = mujoco.MjModel.from_xml_path("so101_new_calib.xml")
    outside_range(model, names, logs[0]["angles"])   # [0.0, 0.0, 0.12, ...]: 12% past the elbow's range

### `actuatorid.calibrate.parse_acceleration`

```python
def parse_acceleration(value)
```

--acceleration as fit\_arm takes it: None, "fit", one limit, or one per joint ("none/none/40").

Example:

    >>> from actuatorid.calibrate import parse_acceleration
    >>> parse_acceleration("none"), parse_acceleration("fit"), parse_acceleration("40")
    (None, 'fit', 40.0)
    >>> parse_acceleration("none/40")
    [None, 40.0]

### `actuatorid.calibrate.fit`

```python
def fit(args, logs, start)
```

The fit and the acceleration limit of every joint, chosen in Julia on these logs if `args.acceleration` is "fit".

Example:

    from actuatorid.calibrate import fit

    result, acceleration = fit(args, logs, start)   # args from the actuatorid-calibrate parser
    acceleration                                    # limit per joint, inf for none

### `actuatorid.calibrate.sample_rate`

```python
def sample_rate(logs)
```

Median samples per second over all logs.

Example:

    >>> import numpy as np
    >>> from actuatorid.calibrate import sample_rate
    >>> round(sample_rate([{"t": np.arange(0, 2, 1 / 30)}]))
    30

### `actuatorid.calibrate.teleop_start`

```python
def teleop_start(args, logs, start)
```

For a Hub (teleoperation) dataset: the community entry of the servos (library:sts3215-community, or
library:koch-community with args.servos dynamixel) as the start, and the weight of the prior toward it that does best
when all logs but the last are fitted and the last one scored. The log kept out of the whole fit is not used. On 60
public SO-101 arms this beat both the plain fit and the community values (benchmark/results/teleop\_prior.md, median
held-out error 21.6 mrad against 23.2 and 29.1), on 40 Koch arms 37.3 against 40.2 and 42.2
(benchmark/results/koch\_prior.md).

Example:

    start, prior = teleop_start(args, logs[:-1], start)   # logs fitted; prior in rad, one of PRIORS

### `actuatorid.calibrate.fit_each`

```python
def fit_each(args, logs, joints, acceleration)
```

Each log fitted alone from the joint fit's values, with its acceleration limit, for `ranges.from_logs`.

All at once and without standard errors. They start near their optimum, so they stop once a step gains
less than 1e-6 of the error: on the 2026-12-15 leader logs a quarter of the time, ranges within 1.4%.

Example:

    from actuatorid.calibrate import fit_each

    each = fit_each(args, logs, result["joints"], acceleration)
    len(each) == len(logs)                # True: one list of joints per log

### `actuatorid.calibrate.main`

```python
def main(argv=None, keep=None)
```

Command line entry point of `actuatorid-calibrate`: record or read logs, fit the arm and write the calibrated model. Run with `--help` for every option.

`keep`, a dict, gets the parsed arguments, the logs, the fit and the acceleration limits, for commands built on
this one (`actuatorid-passport`, `actuatorid-drift`).

Example:

    actuatorid-calibrate --record /dev/ttyACM0 --out my_arm --model so101_new_calib.xml

    from actuatorid.calibrate import main
    state = {}
    main(["a.csv", "b.csv", "c.csv", "--out", "my_arm"], keep=state)
    state["result"]["joints"][0]["stderr"]["delay"]   # s

### `actuatorid.calibrate.rms`

```python
def rms(error)
```

RMS of an error in rad, in mrad.

### `actuatorid.calibrate.score_community`

```python
def score_community(args, names, test)
```

The angles library:sts3215-community predicts on the log kept out, or None off the SO-100/SO-101 joints.

### `actuatorid.calibrate.results_table`

```python
def results_table(joints, test, model, other, label, community, key, unit, show, title)
```

The held-out error per joint against no model, the compared values or stock model and the community values, as a table.

### `actuatorid.calibrate.no_error_bars`

```python
def no_error_bars(joints)
```

True when every fitted value of every joint has an infinite standard error: no error bars at all for this fit.

### `actuatorid.calibrate.not_pinned_line`

```python
def not_pinned_line(joints)
```

One line naming the fitted values the logs do not pin down (an infinite standard error), and how to pin them, or None.

Example:

    >>> from actuatorid.calibrate import not_pinned_line
    >>> not_pinned_line([{"name": "gripper", "stderr": {"delay": float("inf"), "kp": 0.4}}])[:33]
    'not pinned: gripper delay. These '

### `actuatorid.calibrate.summary`

```python
def summary(joints, test, model, other, label, community, wrote, extra, next_step)
```

The closing block: the held-out error against the others, the files written, notes and the command to run next.

### `actuatorid.calibrate.firmware`

```python
def firmware(args, logs, start, names, reference=None, stock=None)
```

`actuatorid-calibrate --actuator firmware`: fit the firmware model, score it on the log kept out and write its values file.

Example:

    actuatorid-calibrate logs/*.csv --actuator firmware --out my_arm   # writes my_arm.toml only

## `actuatorid.check`

Check a dataset before fitting, no Julia needed. Command line: `actuatorid-check`.

### `actuatorid.check.default_names`

```python
def default_names(count)
```

SO-101 joint names for 6 joints, else joint1, joint2, ...

Example:

    >>> from actuatorid.check import default_names
    >>> default_names(3)
    ['joint1', 'joint2', 'joint3']

### `actuatorid.check.info_names`

```python
def info_names(info)
```

Joint names from a LeRobot meta/info.json, read into a dict; raises ValueError if action and observation.state differ.

Example:

    >>> from actuatorid.check import info_names
    >>> feature = {"names": ["shoulder_pan.pos", "gripper.pos"]}
    >>> info_names({"features": {"action": feature, "observation.state": feature}})
    ['shoulder_pan', 'gripper']

### `actuatorid.check.raw_episodes`

```python
def raw_episodes(path, chosen=None)
```

Episodes of one parquet file as stored: t, commands and angles in the dataset's own units.

Example:

    from actuatorid.check import raw_episodes

    logs = raw_episodes("file-000.parquet", chosen=[0, 1])
    logs[0]["commands"].shape             # (frames, joints), in the dataset's units

### `actuatorid.check.load_parquets`

```python
def load_parquets(paths)
```

(logs, names, info) from local parquet files; names from a meta/info.json above them when there is one.

Example:

    from actuatorid.check import load_parquets

    logs, names, info = load_parquets(["data/chunk-000/file-000.parquet"])

### `actuatorid.check.load_hub`

```python
def load_hub(repo, chosen=None)
```

(logs, names, info, largest |value| in meta/stats.json or None) of a Hub dataset, episodes `chosen` (default: the first 10).

Example:

    from actuatorid.check import load_hub

    logs, names, info, largest = load_hub("user/so101_dataset", chosen=[0, 1, 2])

### `actuatorid.check.load_csvs`

```python
def load_csvs(paths)
```

(logs, names) from CSVs with columns t, command\_<joint> and angle\_<joint>, in radians.

Example:

    from actuatorid.check import load_csvs

    logs, names = load_csvs(["steps.csv", "slow.csv"])

### `actuatorid.check.is_gripper`

```python
def is_gripper(name)
```

Whether a joint name is a gripper, which LeRobot stores as 0 to 100.

Example:

    >>> from actuatorid.check import is_gripper
    >>> is_gripper("gripper"), is_gripper("elbow_flex")
    (True, False)

### `actuatorid.check.infer_units`

```python
def infer_units(logs, names, largest=None)
```

(units, proven, why) from the joint values, the gripper left out (0 to 100 in every LeRobot mode).

Example:

    from actuatorid.check import infer_units

    infer_units(logs, names)
    # ('degrees', False, 'values stay within 60: degrees or normalized, not provable from the data; ...')

### `actuatorid.check.to_radians`

```python
def to_radians(units, names, range_deg=None)
```

Per joint factor from the stored values to radians, as actuatorid.lerobot reads them.

Example:

    >>> from actuatorid.check import to_radians
    >>> to_radians("degrees", ["shoulder_pan", "elbow_flex"])
    array([0.01745329, 0.01745329])

### `actuatorid.check.frame_rate`

```python
def frame_rate(logs)
```

Frames per second of the logs, from the median time step.

Example:

    >>> import numpy as np
    >>> from actuatorid.check import frame_rate
    >>> round(frame_rate([{"t": np.arange(0, 10, 1 / 30)}]))
    30

### `actuatorid.check.delay`

```python
def delay(logs, i, fps, most=0.5)
```

(lag in frames, peak correlation) of the state's velocity behind the command's, over lags -5 frames to `most` s.

Example:

    from actuatorid.check import delay

    lag, peak = delay(logs, 0, fps=30.0)  # (3.2, 0.97): the state follows the command 3.2 frames later

### `actuatorid.check.analyze`

```python
def analyze(logs, names, fps)
```

Per joint numbers, from logs in degrees (normalized data: about one unit per degree).

Example:

    from actuatorid.check import analyze

    rows = analyze(logs, names, fps=30.0)
    rows[0]["name"], rows[0]["gap"], rows[0]["delay_ms"]   # ('shoulder_pan', 0.0, 106.6)

### `actuatorid.check.outside_model`

```python
def outside_model(model_path, names, logs_rad)
```

{joint: share of samples past the model's joint range}; joints not in the model, or without a range, left out.

Example:

    from actuatorid.check import outside_model

    outside_model("so101_new_calib.xml", names, logs_rad)   # {'shoulder_pan': 0.0, 'elbow_flex': 0.12, ...}

### `actuatorid.check.grade`

```python
def grade(value, limits, gripper=False)
```

OK, WARN or FAIL for a value against its (warn, fail) limits; a gripper never fails.

Example:

    >>> from actuatorid.check import RANGE_GAP, grade
    >>> grade(4.0, RANGE_GAP), grade(12.0, RANGE_GAP), grade(12.0, RANGE_GAP, gripper=True)
    ('OK', 'FAIL', 'WARN')

### `actuatorid.check.verdicts`

```python
def verdicts(rows, units, proven, why, fps, model=None)
```

[(item, status, text)] for the whole dataset, worst joint named.

Example:

    from actuatorid.check import analyze, infer_units, verdicts

    units, proven, why = infer_units(logs, names)
    verdicts(analyze(logs, names, 30.0), units, proven, why, 30.0)
    # [('units', 'WARN', 'degrees: values stay within 60: ...'), ('range gap', 'OK', 'every joint within 5 deg'), ...]

### `actuatorid.check.table`

```python
def table(rows, model=False)
```

The per joint numbers of `analyze` as an aligned table with a units line, with the model column when `model` is set.

Example:

    from actuatorid.check import analyze, table

    print(table(analyze(logs, names, 30.0)))
    #   joint         command        state          range gap  at limit  offset  delay
    #                 deg            deg            deg        %         deg     ms
    #   ------------  -------------  -------------  ---------  --------  ------  -----
    #   shoulder_pan  -60.0 to 60.0  -60.0 to 60.0        0.0       0.0             107

### `actuatorid.check.main`

```python
def main(argv=None)
```

Command line entry point of `actuatorid-check`: check a dataset before fitting, no Julia needed. Run with `--help` for every option.

Example:

    actuatorid-check --hf-dataset user/so101_dataset

## `actuatorid.passport`

A one-page report of an arm's fit, to keep or share. Command line: `actuatorid-passport`.

### `actuatorid.passport.load_spread`

```python
def load_spread(path=PUBLIC)
```

The public arms' spread: ({joint: {value: [25th, 50th, 75th percentile], "acceleration\_arms": count}}, number of arms).

Example:

    >>> from actuatorid.passport import load_spread
    >>> spread, arms = load_spread()
    >>> arms, len(spread["elbow_flex"]["delay"])
    (60, 3)

### `actuatorid.passport.meaning`

```python
def meaning(name, values, spread, arms)
```

Plain sentences on one joint's fit next to the public arms: delay, stiffness and friction against the middle
half of their fits, and the acceleration limit. `values` is a joint's values ({"delay": 0.023, ...}).

Example:

    >>> from actuatorid.passport import meaning
    >>> spread = {"elbow_flex": {"delay": [0.010, 0.012, 0.015], "kp": [9.0, 14.0, 17.0], "acceleration_arms": 30}}
    >>> meaning("elbow_flex", {"delay": 0.023, "kp": 15.0}, spread, 60)[:2]
    ['delay 23 ms, higher than the middle half of 60 public arms (10 to 15 ms)', 'stiffness 15 N m/rad, inside the middle half of 60 public arms (9 to 17)']
    >>> meaning("elbow_flex", {"delay": 0.023}, spread, 60)[-1]
    'no acceleration limit found; 30 of 60 public arms have one on this joint'

### `actuatorid.passport.band`

```python
def band(value, quartiles)
```

"low", "typical" or "high" for `value` against the public arms' [25th, 50th, 75th] percentiles, coloured on a terminal.

### `actuatorid.passport.next_to`

```python
def next_to(joints, spread)
```

The fitted stiffness, friction, delay and acceleration limit of each joint as one table, with where each of the
first three falls among the public arms (low, typical, high). Values the logs do not pin carry a "\*".

Example:

    >>> from actuatorid.passport import next_to
    >>> spread = {"elbow_flex": {"kp": [9.0, 14.0, 17.0], "friction": [0.1, 0.2, 0.3], "delay": [0.010, 0.012, 0.015]}}
    >>> joint = {"name": "elbow_flex", "values": {"kp": 15.0, "friction": 0.5, "delay": 0.023}, "stderr": {"kp": 0.4, "friction": 0.01, "delay": 0.001}}
    >>> print(next_to([joint], spread))
      joint       stiffness  friction  delay  accel limit  vs public arms
                    N m/rad       N m     ms  rad/s^2      stiffness, friction, delay
      ----------  ---------  --------  -----  -----------  --------------------------
      elbow_flex       15.0     0.500     23  none         typical, high, high

### `actuatorid.passport.score`

```python
def score(arm, names, joints, acceleration, test, model=None, community=True)
```

Error on the log kept out, mrad RMS per joint, and the simulated angles, for: no model (the command as the angle),
this arm's fit, library:sts3215-community (`community=True`) and the stock MuJoCo model `model` (a .xml path).

Example:

    from actuatorid.passport import score

    errors, traces = score(arm, names, result["joints"], acceleration, logs[-1], "so101_new_calib.xml")
    errors["fitted"][2], errors["stock"][2]   # elbow_flex, mrad

### `actuatorid.passport.save_summary`

```python
def save_summary(summary, path)
```

Write a passport summary (see `summary`) as TOML; `actuatorid.load_values` and `actuatorid-drift` read it.

Example:

    >>> import os, tempfile
    >>> from actuatorid.passport import save_summary
    >>> from actuatorid.sim import load_values
    >>> path = os.path.join(tempfile.mkdtemp(), "arm_passport.toml")
    >>> save_summary({"metadata": {"date": "2026-12-24", "arm": "so101"}, "joints": [{"name": "elbow_flex",
    ...     "values": {"kp": 15.0, "delay": 0.023}, "stderr": {"kp": 0.4, "delay": math.inf}, "heldout": {"fitted": 9.1}}]}, path)
    >>> load_values(path)["elbow_flex"]["stderr"]
    {'kp': 0.4, 'delay': inf}

### `actuatorid.passport.bars`

```python
def bars(errors, names, keys)
```

An SVG bar chart of the held-out error per joint, one bar per entry of `keys` in `errors`.

Example:

    >>> from actuatorid.passport import bars
    >>> bars({"none": [40.0, 30.0], "fitted": [10.0, 8.0]}, ["elbow_flex", "gripper"], ["none", "fitted"]).count("<rect")
    4

### `actuatorid.passport.trace`

```python
def trace(t, series, width=900, height=240, points=800)
```

An SVG line chart of angles over time; `series` maps a key of COLORS (or "measured") to one column of angles, rad.

Example:

    >>> import numpy as np
    >>> from actuatorid.passport import trace
    >>> t = np.linspace(0, 10, 2000)
    >>> trace(t, {"measured": np.sin(t), "fitted": np.sin(t - 0.01)}).count("<polyline")
    2

### `actuatorid.passport.share_steps`

```python
def share_steps(path, name)
```

The steps to contribute a passport to the public values dataset through a pull request. Nothing is uploaded here.

Example:

    >>> from actuatorid.passport import share_steps
    >>> "--create-pr" in share_steps("my_arm_passport.toml", "my_arm")
    True

### `actuatorid.passport.page`

```python
def page(summary, errors, traces, test, names, drift_lines=None, share=None)
```

The passport as one self-contained HTML page (a string): no scripts, no files to load.

Example:

    from actuatorid.passport import page

    Path("my_arm_passport.html").write_text(page(summary, errors, traces, logs[-1], names))

### `actuatorid.passport.main`

```python
def main(argv=None)
```

Command line entry point of `actuatorid-passport`: fit through actuatorid-calibrate, then write the passport page
and summary. Returns 0, or what actuatorid-calibrate returned if it stopped early. Run with `--help` for every option.

Example:

    actuatorid-passport hardware/logs/so101_arm_*.csv --out my_arm --before old_passport.toml --share

## `actuatorid.drift`

Has the arm drifted since an earlier fit? Command line: `actuatorid-drift`.

### `actuatorid.drift.compare`

```python
def compare(joints, reference, k=2.0, relative=0.15, delay=0.003)
```

One row per joint and value both sides have: (joint, key, fitted, reference, change %, stderr, drifted).

`joints` is `fit_arm(...)["joints"]`, `reference` {joint: {key: value}} as `sim.load_values`
returns it. Change % is None when the reference is 0 (below 1e-9) or either side is not finite. Drifted is
True or False when today's standard error is finite, None when it is not (no error bar, as for
the acceleration limit, or a value the log does not pin down). A flag also needs a change above
`relative` of the reference value, or above `delay` seconds for the delay (3 physics steps of 1 ms).
A reference joint with a "stderr" table (a passport file) widens the band: the two errors are combined, as in
ActuatorID.jl's `drift`.

Example:

    >>> from actuatorid.drift import compare
    >>> today = [{"name": "elbow_flex", "values": {"kp": 20.0}, "stderr": {"kp": 0.5}}]
    >>> compare(today, {"elbow_flex": {"kp": 16.0}})[0][4:]
    (25.0, 0.5, True)
    >>> compare(today, {"elbow_flex": {"kp": 16.0, "stderr": {"kp": 2.0}}})[0][6]   # 4 within 2 x 2.06
    False

### `actuatorid.drift.table`

```python
def table(rows, k=2.0)
```

`compare`'s rows as an aligned table (value, unit, before, after, change, verdict) and a closing line.
The verdict is drift, ok, or n/a for a value without a finite error bar, which is not judged.

Example:

    >>> from actuatorid.drift import table
    >>> print(table([("elbow_flex", "kp", 18.5, 16.0, 15.6, 0.3, True), ("elbow_flex", "delay", 0.021, 0.020, 5.0, 0.001, False)]))
      joint       value  unit     before  after  change  verdict
      ----------  -----  -------  ------  -----  ------  -------
      elbow_flex  kp     N m/rad      16   18.5    +16%  drift
      elbow_flex  delay  ms         20.0   21.0     +5%  ok
    <BLANKLINE>
    drifted: elbow_flex

### `actuatorid.drift.load`

```python
def load(path)
```

An earlier values or passport file: ({joint: values}, the day it was fitted). The day is the passport's date,
else the file's last change.

Example:

    from actuatorid.drift import load

    values, day = load("my_arm_passport.toml")
    day                                       # "2026-12-15"

### `actuatorid.drift.as_joints`

```python
def as_joints(values)
```

A values or passport file, as `load_values` reads it, in the shape of `fit_arm(...)["joints"]` (with the passport's
standard errors, if any), for `compare`.

Example:

    >>> from actuatorid.drift import as_joints
    >>> as_joints({"elbow_flex": {"name": "elbow_flex", "kp": 15.0, "heldout_mrad": 9.0, "stderr": {"kp": 0.4}}})
    [{'name': 'elbow_flex', 'values': {'kp': 15.0}, 'stderr': {'kp': 0.4}}]

### `actuatorid.drift.lines`

```python
def lines(rows, day, k=3.0)
```

`compare`'s rows as plain sentences: one per value that drifted, then a line on the rest.

Example:

    >>> from actuatorid.drift import lines
    >>> rows = [("elbow_flex", "kp", 18.5, 17.0, 8.8, 0.3, True), ("elbow_flex", "delay", 0.021, 0.013, 61.5, 0.001, True),
    ...         ("gripper", "kp", 17.0, 17.0, 0.0, 0.1, False), ("gripper", "acceleration", 40.0, 40.0, 0.0, float("nan"), None)]
    >>> print("\n".join(lines(rows, "2026-12-15")))
    elbow_flex: kp 9% higher than on 2026-12-15 (18.5, was 17; beyond the 3 sigma band)
    elbow_flex: delay 8.0 ms longer than on 2026-12-15 (21 ms, was 13 ms; beyond the 3 sigma band)
    2 of 3 values with error bars drifted; 1 without error bars not judged

### `actuatorid.drift.main`

```python
def main(argv=None)
```

Command line entry point of `actuatorid-drift`: compare today's fit with an earlier one. Returns 1 if a value drifted,
0 if none did (2 for a usage error), for scripts. Run with `--help` for every option.

Example:

    actuatorid-drift my_arm_passport.toml today_passport.toml
    actuatorid-drift my_arm_passport.toml --logs a.csv b.csv c.csv d.csv --out today || echo "recalibrate"

## `actuatorid.compare`

Line up a real log with a simulated one: error, lag, zero offset, sign and gain per joint, no Julia needed. Command line: `actuatorid compare`.

### `actuatorid.compare.read`

```python
def read(path, names=None)
```

{"t", "angles", "names"} (and "commands" when every joint has one) from a CSV with columns t and angle\_<joint>
(and command\_<joint>), radians. `names` picks the joints (default: every angle\_ column).

Example:

    >>> import os, tempfile
    >>> from actuatorid.compare import read
    >>> path = os.path.join(tempfile.mkdtemp(), "log.csv")
    >>> _ = open(path, "w").write("t,command_elbow,angle_elbow\n0,0.1,0.0\n0.01,0.1,0.05\n")
    >>> log = read(path)
    >>> log["names"], log["angles"].shape, "commands" in log
    (['elbow'], (2, 1), True)

### `actuatorid.compare.compare`

```python
def compare(real, sim, names=None, most_lag=0.5, zero=ZERO)
```

How a simulated run differs from a real log of the same commands, per joint.

`real` and `sim` are CSV paths (see `read`) or dicts with "t" (s) and "angles" (one column
per joint, rad; "names" too, or pass `names`). Both are put on the real log's sample times.
The time offset is the shift, up to `most_lag` s, that best lines up the joint velocities of
the two; positive means the real arm moves after the simulation. Returns {"lag", "names", "rows"}
with one row per joint: `rms_raw` (as given) and `rms` (lined up), rad; `lag`, that joint's
own offset, s; `offset`, the median of real minus simulated angle once lined up (with the
sign flipped back if the gain is negative), rad; `gain`, the slope of real against simulated
angle (nan for a joint that barely moved); `flags`, plain words for a likely zero error,
flipped sign or scale mismatch. A zero error is flagged when the offset is over `zero` rad
and larger than the error left once it is removed.

Example:

    >>> import numpy as np
    >>> from actuatorid.compare import compare
    >>> t = np.arange(0, 4, 0.01)
    >>> move = np.column_stack([np.sin(2 * t), 0.5 * np.sin(3 * t), np.cos(t)])
    >>> sim = {"t": t, "angles": move, "names": ["pan", "lift", "elbow"]}
    >>> late = np.column_stack([np.interp(t - 0.03, t, m) for m in move.T])   # the real arm lags 30 ms
    >>> real = {"t": t, "angles": late * [1, -1, 1] + [0, 0, 0.1]}           # lift flipped, elbow zero 0.1 rad off
    >>> out = compare(real, sim)
    >>> round(out["lag"], 2)                                            # s
    0.03
    >>> [(r["joint"], r["flags"]) for r in out["rows"]]
    [('pan', []), ('lift', ['sign flipped']), ('elbow', ['zero off by +5.7 deg'])]

### `actuatorid.compare.replay_servos`

```python
def replay_servos(model, values, names, t, commands, angles0)
```

Joint angles at the times `t` of `model` driven through `Servos(model, values, names)`, from `angles0` at rest:
the fitted values with their delay, firmware ramp and load-dependent gain, as `compare --model --values` runs it.

Example:

    angles = replay_servos(mujoco.MjModel.from_xml_path("so101_new_calib.xml"), "my_arm.toml", names, t, commands, angles0)

### `actuatorid.compare.table`

```python
def table(result)
```

`compare`'s result as a table in mrad, ms and degrees, and a closing line.

Example:

    >>> from actuatorid.compare import table
    >>> row = {"joint": "elbow", "rms_raw": 0.12, "rms": 0.1, "lag": 0.03, "offset": 0.1, "gain": 1.0, "flags": ["zero off by +5.7 deg"]}
    >>> print(table({"lag": 0.03, "rows": [row]}))
      joint  error  lined up  lag  offset  gain  likely cause
              mrad      mrad   ms     deg
      -----  -----  --------  ---  ------  ----  --------------------
      elbow    120       100   30    +5.7  1.00  zero off by +5.7 deg
    <BLANKLINE>
    the real arm lags the simulation by 30 ms overall; check: elbow

### `actuatorid.compare.main`

```python
def main(argv=None)
```

Command line entry point of `actuatorid compare`: line up a real log with a simulated one and print the table.
Returns 1 if a joint is flagged, else 0.

Example:

    actuatorid compare real.csv sim.csv
    actuatorid compare real.csv --model my_arm_model.xml              # replays real.csv's commands in the model
    actuatorid compare real.csv --model so101_new_calib.xml --values my_arm.toml

## `actuatorid.arms`

Shipped arm descriptions, and any arm's description and start from its MJCF, for `fit_arm` and `--arm`.

### `actuatorid.arms.resolve`

```python
def resolve(arm=None, servos='feetech', names=None)
```

(arm description, starting values) for a preset name, an arm description or an MJCF file (see `from_mjcf`);
no arm: SO-101, or the Koch for Dynamixel. `names` picks the joints of an MJCF (default: every hinge joint
an actuator drives).

### `actuatorid.arms.links`

```python
def links(model, names=None)
```

One link per joint in `names` (default: every hinge joint an actuator drives), in the model's joint order.

Bodies without one of those joints are merged into the link they ride on, so other joints
count as locked. Each link has name, parent (index in the list, -1 for the world), position
and rotation in the parent link's frame, axis, mass, com and inertia (about the com, in the
link frame). The same as validation/mujoco\_arm.py, which wrote the shipped descriptions.

### `actuatorid.arms.from_mjcf`

```python
def from_mjcf(xml, arm_path, start_path=None, names=None)
```

Write the arm description (links, for `fit_arm` and `--arm`) and a neutral start of any arm from its MJCF.

`names` picks the joints to fit (default: every hinge joint an actuator drives), each
a hinge on its own body; other joints are held still. The start gives every joint the
neutral servo of so101\_start.toml, by joint position (the last one past six joints), as
koch\_start.toml does for the Koch: a start, not a guess of your servos; the fit moves
away from it. Returns (arm\_path, start\_path); `start_path` defaults to arm\_path with
`_start` added.

Example:

    >>> import os, tempfile, tomllib
    >>> from actuatorid.arms import from_mjcf
    >>> xml = os.path.join(tempfile.mkdtemp(), "two.xml")
    >>> _ = open(xml, "w").write('''<mujoco><worldbody><body name="a"><joint name="j1" axis="0 0 1"/>
    ...   <geom size="0.02 0.1" type="capsule" mass="0.5"/><body pos="0 0 0.2"><joint name="j2" axis="0 1 0"/>
    ...   <geom size="0.02" mass="0.2"/></body></body></worldbody>
    ...   <actuator><position joint="j1"/><position joint="j2"/></actuator></mujoco>''')
    >>> arm, start = from_mjcf(xml, xml.replace(".xml", ".toml"))
    >>> [(j["name"], j["parent"], j["mass"]) for j in tomllib.load(open(arm, "rb"))["joint"]]
    [('j1', 0, 0.5), ('j2', 1, 0.2)]
    >>> [j["name"] for j in tomllib.load(open(start, "rb"))["joint"]]
    ['j1', 'j2']

## `actuatorid.feedforward`

Feedforward commands that make the fitted arm follow a path, in simulation. Command line: `actuatorid compensate`.

### `actuatorid.feedforward.read_path`

```python
def read_path(path, names)
```

(t, path) from a CSV with `t` and `command_<joint>` for every name, t starting at 0.

Example:

    from actuatorid.feedforward import read_path

    t, path = read_path("mid_random1.csv", ["shoulder_pan", "shoulder_lift"])
    path.shape                                # (len(t), 2), rad

### `actuatorid.feedforward.write_commands`

```python
def write_commands(path, t, names, commands)
```

Write `t` and `command_<joint>` columns, rad, the format `read_path` reads.

### `actuatorid.feedforward.report`

```python
def report(names, raw_rmse, rmse)
```

Per joint, the simulated tracking error with the path sent as is and with the compensated commands, as a table.

Example:

    >>> print(report(["elbow_flex"], [0.0123], [0.0031]))
      joint       path sent  compensated
                       mrad         mrad
      ----------  ---------  -----------
      elbow_flex       12.3          3.1
      ----------  ---------  -----------
      all joints       12.3          3.1

### `actuatorid.feedforward.main`

```python
def main(argv=None)
```

Command line entry point of `actuatorid compensate` (and `actuatorid-compensate`): write the commands that make the
simulated arm follow a path, and print its tracking error with them and with the path itself. Run with `--help`.

Example:

    actuatorid compensate path.csv --values my_arm.toml --out commands.csv

## `actuatorid.policy`

The pretrained SO-101 reach policy, in MuJoCo and on the arm. Command line: `actuatorid policy`.

### `actuatorid.policy.pose`

```python
def pose(name)
```

Joint angles (rad, model zero) of a named pose in `actuatorid.record.POSES`: "mid", "high" or "side".

### `actuatorid.policy.parse_target`

```python
def parse_target(text)
```

A pose name or six comma-separated angles in rad; raises ui.UserError outside the trained box.

### `actuatorid.policy.MLP`

```python
class MLP(sizes, params=None, seed=0)
```

tanh MLP, numpy only: `MLP.load(path)(inputs)`. Parameters are a flat vector for training.

### `actuatorid.policy.Reach`

```python
class Reach(net, start, target, speed=SPEED)
```

Commands from measured angles for one reach, the same code in MuJoCo and on the arm.

`Reach(net, start, target)(now, angles)` returns the six position commands (rad) at time `now`
(s from the start of the reach); `net=None` sends the reference alone.

### `actuatorid.policy.Sim`

```python
class Sim(xml, values=VALUES, max_delay=0.05)
```

The SO-101 model in MuJoCo, stock or with fitted values (firmware ramp and delay), ready for `rollout`.

`values=None` is the stock model as downloaded. With values, the delay buffers are sized for
`max_delay` so `randomize` can draw delays up to it per episode.

### `actuatorid.policy.metrics`

```python
def metrics(target, t, angles, commands, reference)
```

Final error (rad, per joint: mean of the last 0.2 s), RMS error to the reference, and peak command step.

### `actuatorid.policy.draw`

```python
def draw(rng, n)
```

`n` start and target pairs inside the training box.

### `actuatorid.policy.plan_counts`

```python
def plan_counts(commands)
```

Goal counts of each servo for commands in rad (model zero).

### `actuatorid.policy.run_arm`

```python
def run_arm(port_name, target, start='mid', net=None, go=False, serial_port=None, torque_limit=TORQUE_LIMIT, out=print)
```

One reach on a real SO-101 follower, through `actuatorid.record.Arm` and its safety checks.

Without `go` nothing is opened or sent: the reach is run in the fitted MuJoCo model from the
start pose and the goal counts are printed. Returns the final error per joint (rad) of the arm
(or of the simulation in a dry run).

### `actuatorid.policy.report`

```python
def report(target, final, out=print, label='final error', extra=())
```

Print the final error per joint (rad in, mrad out), whether the reach succeeded, then any `extra` (label, text) pairs.

### `actuatorid.policy.main`

```python
def main(argv=None)
```

Command line entry point of `actuatorid policy`: run the pretrained SO-101 reach policy in MuJoCo or on the arm.

Example:

    actuatorid policy sim --target high
    actuatorid policy run /dev/ttyACM0 --target high          # dry run
    actuatorid policy run /dev/ttyACM0 --target high --go     # moves the arm

### `actuatorid.policy.view`

```python
def view(sim, angles, t)
```

Replay the reach in the MuJoCo viewer, in real time, then hold the last pose until the window closes.
