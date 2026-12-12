"""Fitted values for Isaac Lab, and ranges for domain randomization. Plain Python, no Julia.

Isaac Lab: one `DelayedPDActuatorCfg` per joint, with the delay in physics steps.

    python -m actuatorid.export isaaclab values.toml --dt 0.005 > so101_actuators.py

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


def isaaclab(values=SO101_VALUES, dt=0.005, ranges=None):
    """Python source of Isaac Lab actuator configs, one `DelayedPDActuatorCfg` per joint.

    Isaac Lab's PD torque is stiffness * (target - q) + damping * (target velocity - v),
    clipped at the effort limit, as in MuJoCo, so `kp`, `kv` and `limit` carry over. The
    joint's own damping and Coulomb friction become `viscous_friction` and `friction`.
    The delay is rounded to physics steps of `dt` seconds; with `ranges` the delay is
    drawn per environment between the smallest and largest one.
    """
    table = load_values(values) if isinstance(values, (str, Path)) else values
    spread = load_ranges(ranges) if isinstance(ranges, (str, Path)) else ranges
    lines = [
        f"# Fitted with ActuatorID.jl. Delays in physics steps of {dt} s: set sim.dt = {dt}.",
        "# Field names of Isaac Lab 2.x main; older releases call actuator_effort_limit effort_limit.",
        "from isaaclab.actuators import DelayedPDActuatorCfg",
        "",
        "ACTUATORS = {",
    ]
    for name, joint in table.items():
        steps = [round(joint["delay"] / dt)] * 2
        if spread and name in spread:
            steps = [round(d / dt) for d in spread[name]["delay"]]
        lines += [
            f'    "{name}": DelayedPDActuatorCfg(',
            f'        joint_names_expr=["{name}"],',
            f"        stiffness={joint['kp']:.6g},",
            f"        damping={joint['kv']:.6g},",
            f"        actuator_effort_limit={joint['limit']:.6g},",
            f"        viscous_friction={joint['damping']:.6g},",
            f"        friction={joint['friction']:.6g},",
            f"        armature={joint['armature']:.6g},",
            f"        min_delay={steps[0]},",
            f"        max_delay={steps[1]},",
            "    ),",
        ]
    return "\n".join(lines + ["}", ""])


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
            delays.append(joint["delay"])
    return delays


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = parser.add_subparsers(dest="command", required=True)
    isaac = sub.add_parser("isaaclab", help="print Isaac Lab actuator configs")
    isaac.add_argument("values", nargs="?", default=SO101_VALUES)
    isaac.add_argument("--dt", type=float, default=0.005, help="physics step of the Isaac Lab simulation, s")
    isaac.add_argument("--ranges", default=None, help="ranges file: draw the delay per environment")
    spread = sub.add_parser("ranges", help="write ranges for domain randomization from several fits")
    spread.add_argument("values", nargs="+")
    spread.add_argument("--margin", type=float, default=0.0)
    spread.add_argument("--out", required=True)
    args = parser.parse_args()
    if args.command == "isaaclab":
        print(isaaclab(args.values, args.dt, args.ranges), end="")
    else:
        if len(args.values) < 2:
            parser.error("ranges need at least two fits")
        save_ranges(ranges_from(args.values, args.margin), args.out)
        print(f"wrote {args.out}")


if __name__ == "__main__":
    main()
