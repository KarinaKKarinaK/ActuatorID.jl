"""Shared pieces of the mujoco.sysid-with-the-same-ramp comparison: log sets and splits, starts,
and one MuJoCo scorer used for every tool. Reads saved CSV logs in hardware/; never touches a serial port.
Set SO101_XML to the official so101_new_calib.xml (SO-ARM100 repository, Simulation/SO101)."""
import os
import tomllib
from pathlib import Path

import mujoco
import numpy as np

REPO = Path(__file__).resolve().parents[2]
HW = REPO / "hardware"
XML = os.environ.get("SO101_XML", "so101_new_calib.xml")
OUT = Path(os.environ.get("AID_OUT", Path(__file__).parent / "fits"))
NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
FIELDS = ("kp", "kv", "damping", "friction", "limit")
ZERO = np.array([2048, 2048, 2048, 2048, 2048, 1426])
POSES = {"mid": [2047, 1400, 2500, 2047, 2047, 2047], "high": [2047, 1700, 2200, 2047, 2047, 2047],
         "side": [2500, 1400, 2500, 2300, 2047, 2047]}
H = 0.001
NSTARTS = 5

REC = HW / "logs_record"
PLAN6 = ["mid_steps", "mid_random1", "high_steps", "high_random1", "side_steps", "side_random1"]
ALL7 = PLAN6 + ["mid_random2"]
LPLAN = ["mid_steps", "mid_random1", "mid_small", "high_steps", "high_random1", "high_small", "side_steps", "side_random1", "side_small"]
ARM2 = sorted((HW / "logs_arm2").glob("*.csv"))

# Last log of the recording plan held out (as actuatorid-calibrate does), and hardware/tool_fits.jl's split (six logs, 26 held out).
# follower day1 and day2: the same arm recorded on two days (hardware/logs_record/follower_*, follower_day2_*).
# Test logs are grouped in clusters (one recording session, or one pose block of a session) for the bootstrap.
SETS = {
    "follower_day1": dict(train=[REC / f"follower_{m}.csv" for m in PLAN6],
                          test={"day1 holdout": [REC / "follower_mid_random2.csv"], "day1 fit on day2 logs": [REC / f"follower_day2_{m}.csv" for m in ALL7]}),
    "follower_day2": dict(train=[REC / f"follower_day2_{m}.csv" for m in PLAN6],
                          test={"day2 holdout": [REC / "follower_day2_mid_random2.csv"], "day2 fit on day1 logs": [REC / f"follower_{m}.csv" for m in ALL7]}),
    "leader": dict(train=[REC / f"leader_small_moves_{m}.csv" for m in LPLAN], test={"leader holdout": [REC / "leader_small_moves_mid_random2.csv"]}),
    "older26": dict(train=[HW / p for p in ("logs_arm/so101_mid_small.csv", "logs_arm/so101_mid_big.csv", "logs_teleop/so101_teleop1.csv",
                                            "logs_arm/so101_high_big.csv", "logs_arm/so101_side_big.csv", "logs_arm/so101_mid_random1.csv")],
                    test={**{f"arm2 {p}": [f for f in ARM2 if f.stem.split("_")[1] == p] for p in ("mid", "high", "side")},
                          "teleop 2-6": [HW / "logs_teleop" / f"so101_teleop{k}.csv" for k in range(2, 7)]}),
}


def load_log(path):
    """t from 0, commands and angles in radians from the model's zero (older hardware/ logs are relative to their pose)."""
    path = Path(path)
    d = np.genfromtxt(path, delimiter=",", names=True)
    c = np.column_stack([d[f"command_{n}"] for n in NAMES])
    a = np.column_stack([d[f"angle_{n}"] for n in NAMES])
    if path.parent.name in ("logs_arm", "logs_arm2", "logs_teleop"):
        pose = "mid" if "teleop" in path.stem else path.stem.split("_")[1]
        off = (np.array(POSES[pose]) - ZERO) * 2 * np.pi / 4096
        c, a = c + off, a + off
    return {"t": d["t"] - d["t"][0], "commands": c, "angles": a}


def start_values(k):
    """Start k for both tools: k = 0 is ActuatorID's neutral start (python/actuatorid/so101_start.toml);
    k > 0 multiplies every value by a factor from 1/2 to 2 (log-uniform), the same factors for both tools."""
    base = tomllib.load(open(REPO / "python/actuatorid/so101_start.toml", "rb"))["joint"]
    base = [{f: j[f] for f in FIELDS + ("delay", "armature", "kp_load")} for j in base]
    if k == 0:
        return base, base
    rng = np.random.default_rng(1000 + k)
    arm_f = float(np.exp(rng.uniform(-np.log(2), np.log(2))))
    out = []
    for j in base:
        new = {f: j[f] * float(np.exp(rng.uniform(-np.log(2), np.log(2)))) for f in FIELDS + ("delay",)}
        new.update(armature=j["armature"] * arm_f, kp_load=0.0)
        out.append(new)
    return out, base


def ramp_series(commands_1ms, start, accel):
    """actuatorid.FirmwareRamp (python/actuatorid/sim.py), copied, applied once per 1 ms step."""
    a = np.broadcast_to(np.asarray(accel, float), (len(NAMES),)).copy()
    lim = np.isfinite(a); a = np.where(lim, a, 1.0)
    goal, speed = np.array(start, float), np.zeros(len(NAMES))
    out = np.empty_like(commands_1ms)
    for k, c in enumerate(commands_1ms):
        gap = c - goal
        wanted = np.sign(gap) * np.minimum(np.sqrt(2 * a * np.abs(gap)), np.abs(gap) / H)
        speed += np.clip(wanted - speed, -a * H, a * H)
        goal = np.where(lim, goal + speed * H, c)
        out[k] = goal
    return out


def controls(log, cmd_delay, accel):
    """What each motor tracks at every 1 ms step: the command sent `cmd_delay` ago (held), through the ramp.
    This is exactly hardware/replay_mujoco.replay, precomputed (the ramp does not depend on the state)."""
    t, c = log["t"], log["commands"]
    steps = np.arange(int(t[-1] / H) + 2) * H
    idx = np.clip(np.searchsorted(t, steps[:, None] - np.asarray(cmd_delay)[None, :], side="right") - 1, 0, len(t) - 1)
    u = c[idx, np.arange(len(NAMES))]
    if accel is not None and np.isfinite(accel).any():
        u = ramp_series(u, log["angles"][0], accel)
    return steps, u


def read_values(path):
    v = tomllib.load(open(path, "rb"))
    joints = v["joint"]
    accel = np.array([j.get("acceleration", np.inf) for j in joints])
    kind = v.get("meta", {}).get("delay_kind", "command")
    return joints, (accel if np.isfinite(accel).any() else None), kind


def model_with(joints):
    spec = mujoco.MjSpec.from_file(XML)
    m = spec.compile()
    m.opt.timestep = H
    m.opt.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    for j in joints:
        dof = m.jnt_dofadr[m.joint(j["name"]).id]; act = m.actuator(j["name"]).id
        m.dof_armature[dof] = j["armature"]; m.dof_damping[dof] = j["damping"]; m.dof_frictionloss[dof] = j["friction"]
        m.actuator_gainprm[act, 0] = j["kp"]; m.actuator_biasprm[act, 1] = -j["kp"]; m.actuator_biasprm[act, 2] = -j["kv"]
        m.actuator_forcerange[act] = [-j["limit"], j["limit"]]
    return m


def simulate(path_values, log):
    """Predicted angles at the log's times. delay_kind 'command': the motor sees the command `delay` late (as all repo
    scorers do). 'output': no command delay, the predicted angle is shifted by `delay` (as mujoco.sysid's SignalTransform fits it)."""
    joints, accel, kind = read_values(path_values)
    d = np.array([j["delay"] for j in joints])
    m = model_with(joints)
    steps, u = controls(log, d if kind == "command" else np.zeros(6), accel)
    data = mujoco.MjData(m)
    qa = [m.jnt_qposadr[m.joint(n).id] for n in NAMES]; act = [m.actuator(n).id for n in NAMES]
    data.qpos[qa] = log["angles"][0]
    q = np.empty((len(steps), 6))
    for k in range(len(steps)):
        q[k] = data.qpos[qa]
        data.ctrl[act] = u[k]
        mujoco.mj_step(m, data)
    shift = d if kind == "output" else np.zeros(6)
    # replay_mujoco takes the state at the first step at or after each sample time
    return np.column_stack([np.interp(log["t"] - shift[i], steps, q[:, i]) for i in range(6)])


def rms5(pred, log):
    """mrad RMS over the five arm joints (gripper left out, as hardware/results/tool_fits.md)."""
    e = 1000 * (pred - log["angles"])[:, :5]
    return float(np.sqrt(np.mean(e ** 2))), float(np.sum(e ** 2)), e.size


def write_values(path, joints, accel, delay_kind, note=""):
    with open(path, "w") as f:
        f.write(f'[meta]\ndelay_kind = "{delay_kind}"\nnote = "{note}"\n\n')
        for name, j, a in zip(NAMES, joints, accel):
            f.write(f'[[joint]]\nname = "{name}"\n' + "".join(f"{k} = {j[k]:.10g}\n" for k in FIELDS + ("delay", "armature")))
            if a is not None and np.isfinite(a):
                f.write(f"acceleration = {a}\n")
            f.write("\n")
