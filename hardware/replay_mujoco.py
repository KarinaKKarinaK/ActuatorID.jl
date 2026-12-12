"""Replay logs of a real SO-101 in MuJoCo and report how far the simulated arm is from the real one.

    python hardware/replay_mujoco.py so101_new_calib.xml hardware/logs/so101_arm_steps2.csv ...
    python hardware/replay_mujoco.py so101_new_calib.xml --fitted hardware/results/so101_calibrated.toml hardware/logs/so101_arm_steps2.csv ...

Without `--fitted` the official model is used as it is. With it, every joint's
armature, damping, friction loss, gains and force range are replaced by the values
in the file, and each command reaches its motor after the fitted delay.

The logs hold angles relative to the pose the arm was in (`--pose`, in encoder
counts, as given to the logger). Count 2048 is taken as the model's zero angle, as
the LeRobot calibration sets it; the gripper's zero is where it is closed.
Needs `mujoco` and `numpy`, and Python 3.11 or newer for `tomllib`.
"""

import argparse
import sys
import tomllib
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).parent.parent / "python"))
from actuatorid.sim import FirmwareRamp  # noqa: E402

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ZERO = {name: 2048 for name in NAMES} | {"gripper": 1426}  # count at the model's zero angle
TIMESTEP = 0.001


def load_model(xml, fitted=None, payload=0.0, payload_at=(0.0, 0.0, -0.08)):
    """The model, with the fitted values in place if given, and the delay of every joint."""
    spec = mujoco.MjSpec.from_file(xml)
    if payload:
        # a small sphere of that mass fixed to the gripper body, touching nothing; in a body
        # of its own, because the model gives the gripper body's inertia and ignores its shapes
        model = spec.compile()
        hand = model.body(model.jnt_bodyid[model.joint("wrist_roll").id]).name
        held = spec.body(hand).add_body(name="payload", pos=list(payload_at))
        held.add_geom(type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.01, 0, 0], mass=payload, contype=0, conaffinity=0)
    model = spec.compile()
    model.opt.timestep = TIMESTEP
    model.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    delay = np.zeros(len(NAMES))
    if fitted:
        with open(fitted, "rb") as file:
            for joint in tomllib.load(file)["joint"]:
                dof = model.jnt_dofadr[model.joint(joint["name"]).id]
                actuator = model.actuator(joint["name"]).id
                model.dof_armature[dof] = joint["armature"]
                model.dof_damping[dof] = joint["damping"]
                model.dof_frictionloss[dof] = joint["friction"]
                model.actuator_gainprm[actuator, 0] = joint["kp"]
                model.actuator_biasprm[actuator, 1] = -joint["kp"]
                model.actuator_biasprm[actuator, 2] = -joint["kv"]
                model.actuator_forcerange[actuator] = [-joint["limit"], joint["limit"]]
                delay[NAMES.index(joint["name"])] = joint["delay"]
    return model, delay


def replay(model, delay, t, commands, angles0, acceleration=None):
    """Joint angles at the times `t` when each motor sees its command `delay` late, through
    the servos' acceleration limit if `acceleration` (rad/s^2) is given."""
    address = [model.jnt_qposadr[model.joint(name).id] for name in NAMES]
    motor = [model.actuator(name).id for name in NAMES]
    data = mujoco.MjData(model)
    data.qpos[address] = angles0
    data.ctrl[motor] = commands[0]
    out = np.zeros((len(t), len(NAMES)))
    sample = 0
    for step in range(int(t[-1] / TIMESTEP) + 2):
        now = step * TIMESTEP
        while sample < len(t) and t[sample] <= now:
            out[sample] = data.qpos[address]
            sample += 1
        # every motor sees the command that was sent `delay` ago
        latest = np.clip(np.searchsorted(t, now - delay, side="right") - 1, 0, len(t) - 1)
        wanted = commands[latest, np.arange(len(NAMES))]
        if acceleration is not None:
            ramp = ramp if step else FirmwareRamp(acceleration, angles0, TIMESTEP)
            wanted = ramp(wanted)
        data.ctrl[motor] = wanted
        mujoco.mj_step(model, data)
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("xml")
    parser.add_argument("logs", nargs="+")
    parser.add_argument("--fitted", default=None, help="values written by hardware/calibrate_so101.jl")
    parser.add_argument("--pose", default="2047,1400,2500,2047,2047,2047", help="counts of the pose, in joint order")
    parser.add_argument("--acceleration", type=float, default=None, help="the servos' acceleration limit, rad/s^2 (SO-101: 39)")
    parser.add_argument("--payload", type=float, default=0.0, help="mass held in the gripper, kg")
    parser.add_argument("--payload-at", default="0,0,-0.08", help="where it sits in the frame of the body the wrist roll turns, m")
    args = parser.parse_args()
    model, delay = load_model(args.xml, args.fitted, args.payload, [float(v) for v in args.payload_at.split(",")])
    offset = np.array([(int(count) - ZERO[name]) * 2 * np.pi / 4096 for name, count in zip(NAMES, args.pose.split(","))])

    print("| Log | " + " | ".join(NAMES) + " | all joints |")
    print("|---|" + "---|" * (len(NAMES) + 1))
    for path in args.logs:
        log = np.genfromtxt(path, delimiter=",", names=True)
        t = log["t"]
        commands = np.column_stack([log[f"command_{name}"] for name in NAMES]) + offset
        angles = np.column_stack([log[f"angle_{name}"] for name in NAMES]) + offset
        error = 1000 * (replay(model, delay, t, commands, angles[0], args.acceleration) - angles)
        cells = [f"{np.sqrt(np.mean(error[:, i] ** 2)):.1f}" for i in range(len(NAMES))]
        print(f"| {path.split('so101_')[-1].removesuffix('.csv')} | " + " | ".join(cells) + f" | {np.sqrt(np.mean(error**2)):.1f} |")

if __name__ == "__main__":
    main()
