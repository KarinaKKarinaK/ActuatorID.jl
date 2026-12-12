"""Replay held-out SO-101 logs in MuJoCo with and without actuatorid.sim.LoadDependentGain.

    python hardware/replay_mujoco_load_gain.py so101_new_calib.xml values.toml [more.toml ...]

Mean mrad RMS over the five joints that move, per set of logs. Uses load_model from
hardware/replay_mujoco.py, with the payload placed in the model for the loaded logs.
"""
import sys, tomllib
from pathlib import Path
HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "python"))
import mujoco, numpy as np
import replay_mujoco as rm
from actuatorid.sim import LoadDependentGain

root = str(HERE) + "/"
POSES = {"mid": "2047,1400,2500,2047,2047,2047", "high": "2047,1700,2200,2047,2047,2047", "side": "2500,1400,2500,2300,2047,2047"}

def replay(model, delay, t, commands, angles0, gain):
    address = [model.jnt_qposadr[model.joint(n).id] for n in rm.NAMES]
    motor = [model.actuator(n).id for n in rm.NAMES]
    data = mujoco.MjData(model)
    data.qpos[address] = angles0
    out = np.zeros((len(t), len(rm.NAMES)))
    sample = 0
    for step in range(int(t[-1] / rm.TIMESTEP) + 2):
        now = step * rm.TIMESTEP
        while sample < len(t) and t[sample] <= now:
            out[sample] = data.qpos[address]; sample += 1
        latest = np.clip(np.searchsorted(t, now - delay, side="right") - 1, 0, len(t) - 1)
        data.ctrl[motor] = commands[latest, np.arange(len(rm.NAMES))]
        if gain: gain(model, data)
        mujoco.mj_step(model, data)
    return out

def score(xml, values, logs, payload, use_gain):
    model, delay = rm.load_model(xml, values, payload)
    with open(values, "rb") as f:
        table = {j["name"]: j for j in tomllib.load(f)["joint"]}
    gain = LoadDependentGain(model, table) if use_gain else None
    per = []
    for path, pose in logs:
        offset = np.array([(int(c) - rm.ZERO[n]) * 2 * np.pi / 4096 for n, c in zip(rm.NAMES, POSES[pose].split(","))])
        log = np.genfromtxt(path, delimiter=",", names=True)
        u = np.column_stack([log[f"command_{n}"] for n in rm.NAMES]) + offset
        q = np.column_stack([log[f"angle_{n}"] for n in rm.NAMES]) + offset
        e = 1000 * (replay(model, delay, log["t"], u, q[0], gain) - q)[:, :5]
        per.append(np.sqrt(np.mean(e ** 2)))
    return np.mean(per)

sets = {
    "250 g, 3 logs": ([(root + f"logs_payload250/so101_{n}.csv", "mid") for n in ("mid_steps2", "mid_random1", "mid_random2")], 0.25),
    "66 to 70 g, 2 logs": ([(root + f"logs_payload/so101_{n}.csv", "mid") for n in ("mid_small", "mid_steps2")], 0.068),
    "empty steps, 12 logs (logs_arm2)": ([(root + f"logs_arm2/so101_{p}_{m}.csv", p) for p in ("mid", "high", "side") for m in ("steps1", "steps2", "big", "random4")], 0.0),
}
xml = sys.argv[1]
print("| Values | " + " | ".join(sets) + " |"); print("|---|" + "---|" * len(sets))
for values in sys.argv[2:]:
    for use in (False, True):
        cells = [f"{score(xml, values, logs, p, use):.1f}" for logs, p in sets.values()]
        print(f"| {values.split('/')[-1]}{' + LoadDependentGain' if use else ''} | " + " | ".join(cells) + " |", flush=True)
