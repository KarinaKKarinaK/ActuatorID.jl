"""Fitted values for Isaac Lab, mjlab and Genesis, and ranges for domain randomization. Plain Python, no Julia.

Isaac Lab 3.x: one actuator config per joint (`--kind delayed_pd`, `delayed_implicit` or
`bam`), mjlab: one `BuiltinPositionActuatorCfg` per joint, Genesis: an `apply(entity)` that
sets the gains, friction and force range, and a command filter for the delay. Delays are
in physics steps. With `--acceleration` (or an acceleration in the values file) the Isaac
Lab and Genesis files also carry a torch `FirmwareRamp`, the same ramp as `actuatorid.FirmwareRamp`.

    python -m actuatorid.export isaaclab values.toml --dt 0.005 > so101_actuators.py
    python -m actuatorid.export mjlab values.toml --dt 0.005 > so101_mjlab.py
    python -m actuatorid.export mjlab library:sts3215-follower       # no arm: measured values, see actuatorid.library
    python -m actuatorid.export library                              # list those
    python -m actuatorid.export genesis values.toml --dt 0.005 --acceleration 39 > so101_genesis.py

Domain randomization: ranges from several fits (other arms, other loads, other days), and
a draw from them for each episode, put straight into a compiled MuJoCo model.

    python -m actuatorid.export ranges a.toml b.toml c.toml --margin 0.1 --out ranges.toml

    from actuatorid.export import load_ranges, sample, set_values
    ranges = load_ranges()                       # the SO-101 ranges shipped here
    delays = set_values(model, sample(ranges, rng))   # at every reset
    delayed = DelayedCommands(delays, model.opt.timestep)
"""

import math
import tomllib
from pathlib import Path

import numpy as np

from . import ui
from .sim import FIRMWARE_ONLY, FIRMWARE_SIM, SO101_VALUES, load_values

SO101_RANGES = Path(__file__).parent / "so101_ranges.toml"
VALUES = ("kp", "kv", "damping", "friction", "limit", "delay", "armature")


def _steps(name, joint, dt, spread):
    """Smallest and largest delay in physics steps of `dt`: the fitted one, or the span of `spread`."""
    if spread and name in spread:
        return [round(d / dt) for d in spread[name]["delay"]]
    return [round(joint["delay"] / dt)] * 2


def _accelerations(table, acceleration):
    """The ramp's limit per joint, rad/s^2: `acceleration` (one value or one per joint) or the file's, inf for none."""
    if acceleration is None:
        return [float(j.get("acceleration", math.inf)) for j in table.values()]
    return [float(a) for a in np.broadcast_to(np.asarray(acceleration, dtype=float), (len(table),))]


# The same ramp as actuatorid.FirmwareRamp, in torch, which Isaac Lab and Genesis both run on.
_RAMP = '''

class FirmwareRamp:
    """The goal the servo really tracks: commands ramped at its acceleration limit, as actuatorid.FirmwareRamp.

    Call once per physics step with the commands, shape (n_joints,) or (n_envs, n_joints),
    and send what it returns as the position target. `reset(start, envs)` at a reset.
    """

    def __init__(self, acceleration, start, timestep):
        start = torch.as_tensor(start, dtype=torch.float32)
        self.acceleration = torch.as_tensor(acceleration, dtype=start.dtype, device=start.device).expand_as(start).clone()
        self.goal, self.speed, self.timestep = start.clone(), torch.zeros_like(start), timestep

    def reset(self, start, envs=...):
        self.goal[envs], self.speed[envs] = torch.as_tensor(start, dtype=self.goal.dtype, device=self.goal.device), 0.0

    def __call__(self, command):
        a, h = self.acceleration, self.timestep
        command, limited = torch.as_tensor(command, dtype=self.goal.dtype, device=self.goal.device), torch.isfinite(a)
        a = torch.where(limited, a, torch.ones_like(a))
        gap = command - self.goal
        wanted = torch.sign(gap) * torch.minimum(torch.sqrt(2 * a * gap.abs()), gap.abs() / h)
        self.speed += torch.clamp(wanted - self.speed, -a * h, a * h)
        self.goal = torch.where(limited, self.goal + self.speed * h, command)
        return self.goal.clone()
'''


def isaaclab(values=SO101_VALUES, dt=0.005, ranges=None, kind="delayed_pd", vin=7.4, kp_fw=32, acceleration=None):
    """Python source of Isaac Lab 3.x actuator configs, one per joint.

    `kind` picks the actuator:

    - "delayed_pd", `DelayedPDActuatorCfg`: Isaac Lab computes the PD torque
      stiffness * (target - q) + damping * (target velocity - v) and clips it at
      `actuator_effort_limit`, so `kp`, `kv` and `limit` carry over.
    - "delayed_implicit", `DelayedImplicitActuatorCfg`: the solver runs the PD law, as
      MuJoCo's position actuator does. Its torque limit is `joint_effort_limit`, since an
      implicit actuator does not clip with `actuator_effort_limit`.
    - "bam", `BamActuatorCfg` (Newton's MJWarp solver, `use_newton_actuators=True`): a
      voltage-driven DC motor. Duty is kp_fw * error_gain * error, at most 1, and the
      torque kt * (duty * vin - kt * v) / R. The fitted values give kt = kv * vin / limit,
      R = kt^2 / kv and error_gain = kp * R / (kt * vin * kp_fw), so the gain, the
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
    """
    if kind not in ("delayed_pd", "delayed_implicit", "bam"):
        raise ValueError("kind must be delayed_pd, delayed_implicit or bam")
    table = load_values(values) if isinstance(values, (str, Path)) else values
    spread = load_ranges(ranges) if isinstance(ranges, (str, Path)) else ranges
    imports = {"delayed_pd": "DelayedPDActuatorCfg", "delayed_implicit": "DelayedImplicitActuatorCfg", "bam": "BamActuatorCfg, BamMotorCfg"}
    ramp = _accelerations(table, acceleration)
    lines = [
        f"# Fitted with ActuatorID.jl. Delays in physics steps of {dt} s: set sim.dt = {dt}.",
        "# Field names of Isaac Lab 3.x; 2.x calls actuator_effort_limit effort_limit and friction is not a torque there.",
        f"from isaaclab.actuators import {imports[kind]}",
        *(["import torch"] if any(map(math.isfinite, ramp)) else []),
        "",
        "ACTUATORS = {",
    ]
    for name, joint in table.items():
        low, high = _steps(name, joint, dt, spread)
        if kind == "bam":
            if joint["kv"] <= 0 or joint["limit"] <= 0:
                raise ValueError(f"{name}: a BAM motor needs kv > 0 and a finite limit > 0")
            kt = joint["kv"] * vin / joint["limit"]
            resistance = kt**2 / joint["kv"]
            error_gain = joint["kp"] * resistance / (kt * vin * kp_fw)
            lines += [
                f'    "{name}": BamActuatorCfg(',
                f'        joint_names_expr=["{name}"],',
                f"        motor=BamMotorCfg(model=\"m1\", kt={kt:.6g}, resistance={resistance:.6g}, error_gain={error_gain:.6g},",
                f"                          max_pwm=1.0, max_current=0.0, friction_base={joint['friction']:.6g}, friction_viscous={joint['damping']:.6g}),",
                f"        kp_fw={kp_fw:g},",
                f"        vin={vin:g},",
                f"        armature={joint['armature']:.6g},",
            ]
        else:
            limit = "actuator_effort_limit" if kind == "delayed_pd" else "joint_effort_limit"
            lines += [
                f'    "{name}": {imports[kind]}(',
                f'        joint_names_expr=["{name}"],',
                f"        stiffness={joint['kp']:.6g},",
                f"        damping={joint['kv']:.6g},",
                f"        {limit}={joint['limit']:.6g},",
                f"        viscous_friction={joint['damping']:.6g},",
                f"        friction={joint['friction']:.6g},",
                f"        armature={joint['armature']:.6g},",
            ]
        lines += [f"        min_delay={low},", f"        max_delay={high},", "    ),"]
    lines.append("}")
    if any(map(math.isfinite, ramp)):
        lines += ["", "# firmware acceleration limit per joint, rad/s^2 (inf: none), for FirmwareRamp(ACCELERATION_LIST, start, sim.dt)",
                  "ACCELERATION = {" + ", ".join(f'"{n}": {_number(a)}' for n, a in zip(table, ramp)) + "}",
                  "ACCELERATION_LIST = list(ACCELERATION.values())"]
        lines += _RAMP.split("\n")[1:-1]
    return "\n".join(lines + [""])


def mjlab(values=SO101_VALUES, dt=0.005, ranges=None):
    """Python source of mjlab actuator configs, one `BuiltinPositionActuatorCfg` per joint.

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
    """
    table = load_values(values) if isinstance(values, (str, Path)) else values
    spread = load_ranges(ranges) if isinstance(ranges, (str, Path)) else ranges
    lines = [
        f"# Fitted with ActuatorID.jl. Delays in physics steps of {dt} s: set the simulation timestep to {dt}.",
        "from mjlab.actuator import BuiltinPositionActuatorCfg",
        "",
        "ACTUATORS = (",
    ]
    for name, joint in table.items():
        low, high = _steps(name, joint, dt, spread)
        lines += [
            "    BuiltinPositionActuatorCfg(",
            f'        target_names_expr=("{name}",),',
            f"        stiffness={joint['kp']:.6g},",
            f"        damping={joint['kv']:.6g},",
            f"        effort_limit={joint['limit']:.6g},",
            f"        armature={joint['armature']:.6g},",
            f"        frictionloss={joint['friction']:.6g},",
            f"        viscous_damping={joint['damping']:.6g},",
            f"        delay_min_lag={low},",
            f"        delay_max_lag={high},",
            "    ),",
        ]
    return "\n".join(lines + [")", ""])


def _number(x):
    return f"{x:.6g}" if math.isfinite(x) else "float(\"inf\")"


def genesis(values=SO101_VALUES, dt=0.005, acceleration=None):
    """Python source that puts fitted values into a built Genesis rigid entity, and filters its commands.

    Genesis' position control is an explicit PD law, computed each substep from the target
    set by `control_dofs_position`: kp * (target - q) - kv * v, clipped to the force range.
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
    """
    table = load_values(values) if isinstance(values, (str, Path)) else values
    names = list(table)
    ramp = _accelerations(table, acceleration)
    column = lambda key: "[" + ", ".join(f"{table[n][key]:.6g}" for n in names) + "]"
    lines = [
        f"# Fitted with ActuatorID.jl. Delays in steps of {dt} s: build the scene with gs.options.SimOptions(dt={dt}).",
        "import torch",
        "",
        "JOINTS = [" + ", ".join(f'"{n}"' for n in names) + "]",
        f"KP = {column('kp')}  # set_dofs_kp, N m/rad",
        f"KV = {column('kv')}  # set_dofs_kv, N m s/rad",
        f"LIMIT = {column('limit')}  # set_dofs_force_range(-LIMIT, LIMIT), N m",
        f"DAMPING = {column('damping')}  # set_dofs_damping, N m s/rad",
        f"FRICTION = {column('friction')}  # set_dofs_frictionloss, N m",
        f"ARMATURE = {column('armature')}  # set_dofs_armature, kg m^2",
        "DELAY_STEPS = [" + ", ".join(str(_steps(n, table[n], dt, None)[0]) for n in names) + "]",
        "ACCELERATION = [" + ", ".join(map(_number, ramp)) + "]  # rad/s^2, inf: no ramp",
        f"DT = {dt}",
        "",
        "",
        "def apply(entity):",
        '    """Put the values into a built entity; returns the local dof index of each joint, for control_dofs_position."""',
        "    dofs = [entity.get_joint(name).dofs_idx_local[0] for name in JOINTS]",
        "    entity.set_dofs_kp(KP, dofs)",
        "    entity.set_dofs_kv(KV, dofs)",
        "    entity.set_dofs_force_range([-x for x in LIMIT], LIMIT, dofs)",
        "    entity.set_dofs_damping(DAMPING, dofs)",
        "    entity.set_dofs_frictionloss(FRICTION, dofs)",
        "    entity.set_dofs_armature(ARMATURE, dofs)",
        "    return dofs",
        "",
        "",
        "class Commands:",
        '    """Each joint\'s command held back by its delay, then ramped. Once per scene.step():',
        "",
        "        commands = Commands(start=entity.get_dofs_position(dofs))",
        "        entity.control_dofs_position(commands(action), dofs)",
        "        scene.step()",
        "",
        "    Until a command is old enough, the first one given is used. `reset(start)` at a reset.",
        '    """',
        "",
        "    def __init__(self, start, steps=DELAY_STEPS, acceleration=ACCELERATION, timestep=DT):",
        "        self.steps, self.history = torch.as_tensor(steps), []",
        "        self.ramp = FirmwareRamp(acceleration, start, timestep)",
        "",
        "    def reset(self, start, envs=...):",
        "        self.history = []",
        "        self.ramp.reset(start, envs)",
        "",
        "    def __call__(self, command):",
        "        command = torch.as_tensor(command, dtype=self.ramp.goal.dtype, device=self.ramp.goal.device)",
        "        self.history = (self.history + [command.clone()])[-(int(self.steps.max()) + 1):]",
        "        past = torch.stack(self.history).movedim(0, -1)  # (..., n_joints, history)",
        "        age = (len(self.history) - 1 - self.steps.to(command.device)).clamp(min=0).expand(command.shape)",
        "        return self.ramp(past.gather(-1, age.unsqueeze(-1)).squeeze(-1))",
    ]
    return "\n".join(lines + _RAMP.split("\n")[1:])


def ranges_from(files, margin=0.0):
    """Per joint and value, the smallest and largest of several fits, widened by `margin` times the middle.

    Use fits that differ in the way the arms you train for will differ: other loads,
    other days, other arms. One fit gives no range at all.

    Example:

        from actuatorid.export import ranges_from

        ranges = ranges_from(["monday.toml", "friday.toml"], margin=0.1)
        ranges["shoulder_pan"]["kp"]          # (low, high), widened by 10% of the middle
    """
    tables = [load_values(f) for f in files]
    ranges = {}
    for name in tables[0]:
        found = [t[name] for t in tables if name in t]
        ranges[name] = {}
        for key in VALUES:
            low, high = min(j[key] for j in found), max(j[key] for j in found)
            extra = margin * (low + high) / 2
            ranges[name][key] = (max(low - extra, 0.0), high + extra)
    return ranges


def save_ranges(ranges, path):
    """Write ranges from `ranges_from` to a TOML file, one `[[joint]]` table each, that `load_ranges` reads.

    Example:

        from actuatorid.export import ranges_from, save_ranges

        save_ranges(ranges_from(["monday.toml", "friday.toml"]), "my_arm_ranges.toml")
    """
    with open(path, "w") as file:
        for name, joint in ranges.items():
            file.write(f'[[joint]]\nname = "{name}"\n' + "".join(f"{k} = [{lo:.6g}, {hi:.6g}]\n" for k, (lo, hi) in joint.items()) + "\n")


def load_ranges(path=SO101_RANGES):
    """Ranges per joint and value from a file written by `save_ranges`; the default is the SO-101's.

    Example:

        >>> from actuatorid.export import load_ranges
        >>> load_ranges()["shoulder_pan"]["kp"]
        (56.325, 395.681)
    """
    with open(path, "rb") as file:
        return {j["name"]: {k: tuple(v) for k, v in j.items() if k != "name"} for j in tomllib.load(file)["joint"]}


def sample(ranges, rng=None):
    """One set of values drawn uniformly from `ranges`, for `set_values` or `apply_values`.

    Example:

        >>> import numpy as np
        >>> from actuatorid.export import load_ranges, sample
        >>> values = sample(load_ranges(), np.random.default_rng(0))
        >>> sorted(values["shoulder_pan"])
        ['armature', 'damping', 'delay', 'friction', 'kp', 'kv', 'limit']
    """
    rng = rng or np.random.default_rng()
    return {name: {k: float(rng.uniform(lo, hi)) for k, (lo, hi) in joint.items()} for name, joint in ranges.items()}


def set_values(model, values):
    """Put values into a compiled `MjModel` in place, cheap enough for every reset.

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
    """
    import mujoco

    delays = []
    for i in range(model.nu):
        joint_id = model.actuator_trnid[i, 0]
        joint = values.get(mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id))
        if joint is None:
            delays.append(0.0)
            continue
        dof = model.jnt_dofadr[joint_id]
        model.dof_armature[dof], model.dof_damping[dof], model.dof_frictionloss[dof] = joint["armature"], joint["damping"], joint["friction"]
        model.actuator_gainprm[i, 0] = joint["kp"]
        model.actuator_biasprm[i, 1], model.actuator_biasprm[i, 2] = -joint["kp"], -joint["kv"]
        model.actuator_forcerange[i] = (-joint["limit"], joint["limit"])
        model.actuator_forcelimited[i] = 1
        samples = model.actuator_history[i, 0] if hasattr(model, "actuator_history") else 0
        if samples and (samples - 1) * model.opt.timestep >= joint["delay"] - 1e-9:
            model.actuator_delay[i] = joint["delay"]
            delays.append(0.0)
        else:
            if samples:
                model.actuator_delay[i] = 0.0  # too long for the buffer: all of it goes to DelayedCommands, none stacks
            delays.append(joint["delay"])
    return delays


def _is_firmware(path):
    """Whether a values file holds firmware-model values (model = "firmware")."""
    try:
        with open(path, "rb") as file:
            return tomllib.load(file).get("model") == "firmware"
    except (OSError, tomllib.TOMLDecodeError):
        return False  # a preset or library name, or an unreadable file: load_values reports it


@ui.command
def main():
    """Command line entry point of `actuatorid-export`: write Isaac Lab, mjlab or Genesis configs. Run with `--help` for every option.

    Example:

        actuatorid-export isaaclab my_arm.toml --dt 0.005 --acceleration 40 > my_arm_actuators.py
    """
    parser = ui.ArgumentParser(description=__doc__.split("\n")[0],
                               epilog="examples:\n"
                                      "  actuatorid-export isaaclab my_arm.toml --dt 0.005 > my_arm_actuators.py\n"
                                      "  actuatorid-export mjlab library:sts3215-follower > so101_mjlab.py\n"
                                      "  actuatorid-export ranges a.toml b.toml c.toml --margin 0.1 --out ranges.toml")
    sub = parser.add_subparsers(dest="command", required=True)
    isaac = sub.add_parser("isaaclab", help="print Isaac Lab actuator configs")
    isaac.add_argument("values", nargs="?", default=SO101_VALUES, help="values file or library:<entry> (default: the measured SO-101)")
    isaac.add_argument("--dt", type=float, default=0.005, help="physics step of the Isaac Lab simulation, s")
    isaac.add_argument("--ranges", default=None, help="ranges file: draw the delay per environment")
    isaac.add_argument("--kind", default="delayed_pd", choices=["delayed_pd", "delayed_implicit", "bam"], help="actuator model, see isaaclab()")
    isaac.add_argument("--vin", type=float, default=7.4, help="bam: supply voltage, V")
    isaac.add_argument("--kp-fw", type=float, default=32, help="bam: the servo's P setting")
    isaac.add_argument("--acceleration", type=float, default=None, help="firmware acceleration limit, rad/s^2 (about 39 on the SO-101): adds FirmwareRamp; default: the values file's")
    lab = sub.add_parser("mjlab", help="print mjlab actuator configs")
    lab.add_argument("values", nargs="?", default=SO101_VALUES, help="values file or library:<entry> (default: the measured SO-101)")
    lab.add_argument("--dt", type=float, default=0.005, help="physics step of the mjlab simulation, s")
    lab.add_argument("--ranges", default=None, help="ranges file: the span of the delay")
    gen = sub.add_parser("genesis", help="print Genesis setters and a command filter")
    gen.add_argument("values", nargs="?", default=SO101_VALUES, help="values file or library:<entry> (default: the measured SO-101)")
    gen.add_argument("--dt", type=float, default=0.005, help="time of one scene.step() in the Genesis simulation, s")
    gen.add_argument("--acceleration", type=float, default=None, help="firmware acceleration limit, rad/s^2 (about 39 on the SO-101); default: the values file's, none if it has none")
    spread = sub.add_parser("ranges", help="write ranges for domain randomization from several fits")
    spread.add_argument("values", nargs="+", help="two or more values files")
    spread.add_argument("--margin", type=float, default=0.0, help="widen each range by this share of its width (default 0)")
    spread.add_argument("--out", required=True, help="ranges file to write")
    sub.add_parser("library", help="list the shipped values per servo and arm role")
    args = parser.parse_args()
    for path in [args.values] if isinstance(getattr(args, "values", None), (str, Path)) else getattr(args, "values", None) or []:
        if _is_firmware(path):
            ui.fail(f"{path} holds firmware-model values: {FIRMWARE_ONLY}", FIRMWARE_SIM)
    if args.command == "isaaclab":
        print(isaaclab(args.values, args.dt, args.ranges, args.kind, args.vin, args.kp_fw, args.acceleration), end="")
    elif args.command == "mjlab":
        print(mjlab(args.values, args.dt, args.ranges), end="")
    elif args.command == "library":
        from . import library

        rows = []
        for name in library.entries():
            meta = library.metadata(*name.split("-", 1))
            source = f"{len(meta['source'])} datasets" if isinstance(meta["source"], list) else meta["source"]
            rows.append([f"library:{name}", meta["arm"], str(meta["date"]), f"{float(meta['heldout_mrad']):.1f}", source])
        print(ui.table(["entry", "arm", "date", "held-out", "from"], rows, units=["", "", "", "mrad", ""], indent=0))
    elif args.command == "genesis":
        print(genesis(args.values, args.dt, args.acceleration), end="")
    else:
        if len(args.values) < 2:
            parser.error("ranges need at least two fits")
        save_ranges(ranges_from(args.values, args.margin), args.out)
        print(ui.fields([("wrote", args.out)], indent=0))


if __name__ == "__main__":
    main()
