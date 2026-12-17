"""Fitted values for Isaac Lab and mjlab, and ranges for domain randomization. Plain Python, no Julia.

Isaac Lab 3.x: one actuator config per joint (`--kind delayed_pd`, `delayed_implicit` or
`bam`), mjlab: one `BuiltinPositionActuatorCfg` per joint, delays in physics steps.

    python -m actuatorid.export isaaclab values.toml --dt 0.005 > so101_actuators.py
    python -m actuatorid.export mjlab values.toml --dt 0.005 > so101_mjlab.py
    python -m actuatorid.export mjlab library:sts3215-follower       # no arm: measured values, see actuatorid.library
    python -m actuatorid.export library                              # list those

Domain randomization: ranges from several fits (other arms, other loads, other days), and
a draw from them for each episode, put straight into a compiled MuJoCo model.

    python -m actuatorid.export ranges a.toml b.toml c.toml --margin 0.1 --out ranges.toml

    from actuatorid.export import load_ranges, sample, set_values
    ranges = load_ranges()                       # the SO-101 ranges shipped here
    delays = set_values(model, sample(ranges, rng))   # at every reset
    delayed = DelayedCommands(delays, model.opt.timestep)
"""

import argparse
import tomllib
from pathlib import Path

import numpy as np

from .sim import SO101_VALUES, load_values

SO101_RANGES = Path(__file__).parent / "so101_ranges.toml"
VALUES = ("kp", "kv", "damping", "friction", "limit", "delay", "armature")


def _steps(name, joint, dt, spread):
    """Smallest and largest delay in physics steps of `dt`: the fitted one, or the span of `spread`."""
    if spread and name in spread:
        return [round(d / dt) for d in spread[name]["delay"]]
    return [round(joint["delay"] / dt)] * 2


def isaaclab(values=SO101_VALUES, dt=0.005, ranges=None, kind="delayed_pd", vin=7.4, kp_fw=32):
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
    """
    if kind not in ("delayed_pd", "delayed_implicit", "bam"):
        raise ValueError("kind must be delayed_pd, delayed_implicit or bam")
    table = load_values(values) if isinstance(values, (str, Path)) else values
    spread = load_ranges(ranges) if isinstance(ranges, (str, Path)) else ranges
    imports = {"delayed_pd": "DelayedPDActuatorCfg", "delayed_implicit": "DelayedImplicitActuatorCfg", "bam": "BamActuatorCfg, BamMotorCfg"}
    lines = [
        f"# Fitted with ActuatorID.jl. Delays in physics steps of {dt} s: set sim.dt = {dt}.",
        "# Field names of Isaac Lab 3.x; 2.x calls actuator_effort_limit effort_limit and friction is not a torque there.",
        f"from isaaclab.actuators import {imports[kind]}",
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
    return "\n".join(lines + ["}", ""])


def mjlab(values=SO101_VALUES, dt=0.005, ranges=None):
    """Python source of mjlab actuator configs, one `BuiltinPositionActuatorCfg` per joint.

    mjlab builds MuJoCo position actuators from them, so every value carries over as in
    `sim.apply_values`: `kp`, `kv` and `limit` as stiffness, damping and effort limit, the
    joint's damping and friction as `viscous_damping` and `frictionloss`. The delay goes
    into mjlab's own command delay, in physics steps of `dt` seconds (mjlab samples a lag
    from the span each step); with `ranges` the span covers the smallest to largest delay.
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


def ranges_from(files, margin=0.0):
    """Per joint and value, the smallest and largest of several fits, widened by `margin` times the middle.

    Use fits that differ in the way the arms you train for will differ: other loads,
    other days, other arms. One fit gives no range at all.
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
    with open(path, "w") as file:
        for name, joint in ranges.items():
            file.write(f'[[joint]]\nname = "{name}"\n' + "".join(f"{k} = [{lo:.6g}, {hi:.6g}]\n" for k, (lo, hi) in joint.items()) + "\n")


def load_ranges(path=SO101_RANGES):
    with open(path, "rb") as file:
        return {j["name"]: {k: tuple(v) for k, v in j.items() if k != "name"} for j in tomllib.load(file)["joint"]}


def sample(ranges, rng=None):
    """One set of values drawn uniformly from `ranges`, for `set_values` or `apply_values`."""
    rng = rng or np.random.default_rng()
    return {name: {k: float(rng.uniform(lo, hi)) for k, (lo, hi) in joint.items()} for name, joint in ranges.items()}


def set_values(model, values):
    """Put values into a compiled `MjModel` in place, cheap enough for every reset.

    Same fields as `sim.apply_values`, which works on a spec before compiling. The delay
    goes into MuJoCo's actuator delay when the model was compiled with a buffer long enough
    for it (from `apply_values` with the largest delay you will draw); call `sim.prime`
    after the reset. Returns the delay each actuator still needs from `DelayedCommands`.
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


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = parser.add_subparsers(dest="command", required=True)
    isaac = sub.add_parser("isaaclab", help="print Isaac Lab actuator configs")
    isaac.add_argument("values", nargs="?", default=SO101_VALUES)
    isaac.add_argument("--dt", type=float, default=0.005, help="physics step of the Isaac Lab simulation, s")
    isaac.add_argument("--ranges", default=None, help="ranges file: draw the delay per environment")
    isaac.add_argument("--kind", default="delayed_pd", choices=["delayed_pd", "delayed_implicit", "bam"], help="actuator model, see isaaclab()")
    isaac.add_argument("--vin", type=float, default=7.4, help="bam: supply voltage, V")
    isaac.add_argument("--kp-fw", type=float, default=32, help="bam: the servo's P setting")
    lab = sub.add_parser("mjlab", help="print mjlab actuator configs")
    lab.add_argument("values", nargs="?", default=SO101_VALUES)
    lab.add_argument("--dt", type=float, default=0.005, help="physics step of the mjlab simulation, s")
    lab.add_argument("--ranges", default=None, help="ranges file: the span of the delay")
    spread = sub.add_parser("ranges", help="write ranges for domain randomization from several fits")
    spread.add_argument("values", nargs="+")
    spread.add_argument("--margin", type=float, default=0.0)
    spread.add_argument("--out", required=True)
    sub.add_parser("library", help="list the shipped values per servo and arm role")
    args = parser.parse_args()
    if args.command == "isaaclab":
        print(isaaclab(args.values, args.dt, args.ranges, args.kind, args.vin, args.kp_fw), end="")
    elif args.command == "mjlab":
        print(mjlab(args.values, args.dt, args.ranges), end="")
    elif args.command == "library":
        from . import library

        for name in library.entries():
            meta = library.metadata(*name.split("-", 1))
            print(f"library:{name}  {meta['arm']}, {meta['date']}, held-out {meta['heldout_mrad']} mrad, from {meta['source']}")
    else:
        if len(args.values) < 2:
            parser.error("ranges need at least two fits")
        save_ranges(ranges_from(args.values, args.margin), args.out)
        print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
