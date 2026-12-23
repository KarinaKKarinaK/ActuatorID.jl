"""Fitted values as a plain MJCF: swapped into MuJoCo Menagerie's SO-101, no firmware ramp, no delay.

    python validation/menagerie_plain.py MENAGERIE/robotstudio_so101/so101.xml follower=NO_RAMP.toml leader=NO_RAMP.toml

The NO_RAMP files are fitted without the acceleration ramp, on manual/<arm>_logs (the follower entry's logs; the leader entry now uses all of the day's leader data, hardware/leader_all_data.py):

    actuatorid-calibrate $(ls hardware/logs_2026_12_15/manual/follower_logs/*.csv | sort) --acceleration none --no-ranges-per-log --out follower

Scores the locked held-out set (hardware/logs_2026_12_15/more/<arm>_heldout_b, 6 logs per arm):
RMS over all 6 joints per log, mean over the logs, mrad. The model runs as a Menagerie user loads it
(its own 5 ms step, implicitfast, contacts on); only damping, friction, armature, kp, kv and the force
limit are replaced. Columns: stock, the library entry (fitted with the ramp), the no-ramp fit, the
no-ramp fit with each joint's command delayed in Python, and the no-ramp fit as `python -m actuatorid.sim`
writes it (`write_calibrated`), loaded back from the file with the delay in MuJoCo's actuator `delay`
attribute and no delay in Python; its buffer is primed with the first command (`actuatorid.sim.prime`).
Needs mujoco 3.5 or newer (actuator delay), numpy.
"""
import sys
import tomllib
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "python"))
from actuatorid.sim import prime, write_calibrated  # noqa: E402

LOGS = ROOT / "hardware/logs_2026_12_15/more"
LIBRARY = ROOT / "python/actuatorid/library"
NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


def load(xml, values=None):
    model = mujoco.MjModel.from_xml_path(str(xml))
    delay = np.zeros(6)
    if values:
        v = {j["name"]: j for j in tomllib.load(open(values, "rb"))["joint"]}
        for i, n in enumerate(NAMES):
            j, dof, a = v[n], model.jnt_dofadr[model.joint(n).id], model.actuator(n).id
            model.dof_armature[dof], model.dof_damping[dof], model.dof_frictionloss[dof] = j["armature"], j["damping"], j["friction"]
            model.actuator_gainprm[a, 0], model.actuator_biasprm[a, 1], model.actuator_biasprm[a, 2] = j["kp"], -j["kp"], -j["kv"]
            model.actuator_forcerange[a] = [-j["limit"], j["limit"]]
            delay[i] = j["delay"]
    return model, delay


def exported(xml, values):
    """The model file `write_calibrated` writes, loaded back: delays in the XML, none left for Python."""
    out = Path(xml).with_name("_menagerie_plain_exported.xml")  # next to the meshes
    try:
        if any(write_calibrated(xml, out, values)):
            sys.exit("this MuJoCo has no actuator delay (3.5 or newer has)")
        return mujoco.MjModel.from_xml_path(str(out))
    finally:
        out.unlink(missing_ok=True)


def replay(model, delay, t, cmd, q0):
    adr = [model.jnt_qposadr[model.joint(n).id] for n in NAMES]
    act = [model.actuator(n).id for n in NAMES]
    d = mujoco.MjData(model)
    d.qpos[adr] = q0
    d.ctrl[act] = cmd[0]
    prime(model, d)  # MuJoCo's own delay buffer, if the model has one
    out, k, h = np.zeros((len(t), 6)), 0, model.opt.timestep
    for step in range(int(t[-1] / h) + 2):
        now = step * h
        while k < len(t) and t[k] <= now + 1e-9:
            out[k] = d.qpos[adr]
            k += 1
        idx = np.clip(np.searchsorted(t, now - delay, side="right") - 1, 0, len(t) - 1)
        d.ctrl[act] = cmd[idx, np.arange(6)]
        mujoco.mj_step(model, d)
    return out


def score(model, delay, logs):
    errors = []
    for path in logs:
        L = np.genfromtxt(path, delimiter=",", names=True)
        t, cmd = L["t"] - L["t"][0], np.column_stack([L[f"command_{n}"] for n in NAMES])
        q = np.column_stack([L[f"angle_{n}"] for n in NAMES])
        errors.append(1000 * np.sqrt(np.mean((replay(model, delay, t, cmd, q[0]) - q) ** 2)))
    return float(np.mean(errors))


if __name__ == "__main__":
    menagerie, fits = sys.argv[1], dict(a.split("=", 1) for a in sys.argv[2:])
    print("| Arm | Menagerie stock | library entry, plain | no-ramp fit, plain | no-ramp fit + delay | exported XML, MuJoCo delay |\n|---|---|---|---|---|---|")
    for arm, values in fits.items():
        logs = sorted(p for p in (LOGS / f"{arm}_heldout_b").glob("*.csv") if "temperatures" not in p.name)
        stock = score(*load(menagerie), logs)
        lib = load(menagerie, LIBRARY / f"sts3215-{arm}.toml")
        library = score(lib[0], np.zeros(6), logs)
        model, delay = load(menagerie, values)
        print(f"| {arm} | {stock:.1f} | {library:.1f} | {score(model, np.zeros(6), logs):.1f} | {score(model, delay, logs):.1f} | "
              f"{score(exported(menagerie, values), np.zeros(6), logs):.1f} |", flush=True)
