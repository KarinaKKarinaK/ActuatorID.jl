"""The leader arm's 19 held-out logs replayed in MuJoCo with each set of values.

    python hardware/compare_leader.py path/to/so101_new_calib.xml > hardware/results/so101leader_compare.md

Five joints (not the gripper handle), pooled RMS in mrad. Ours with the acceleration limit
calibrate_leader.jl chose (none if 0).
"""
import glob
import sys
from pathlib import Path

import numpy as np

R = Path(__file__).parent
sys.path.insert(0, str(R))
import replay_mujoco as rm  # noqa: E402

POSES = {"mid": "2047,1400,2500,2047,2047,2047", "high": "2047,1700,2200,2047,2047,2047", "side": "2500,1400,2500,2300,2047,2047"}
# LOGS and SUFFIX as for calibrate_leader.jl: the training logs are left out of the scoring
import os
train = tuple(f"mid_{m}.csv" for m in os.environ.get("LOGS", "small,big").split(","))
suffix = os.environ.get("SUFFIX", "")
logs = [p for p in sorted(glob.glob(str(R / "logs_leader" / "so101leader_*.csv"))) if not p.endswith(train)]
acc = float((R / "results" / f"so101leader_acceleration{suffix}.txt").read_text()) or None
MODELS = {
    "official MuJoCo model": (None, None),
    "mujoco.sysid, own delay": (R / "results" / f"so101leader_sysid_fitdelay{suffix}.toml", None),
    "the follower's values (ActuatorID, mixed fit)": (R / "results" / "so101_calibrated_mixed.toml", None),
    "ActuatorID, fitted on the leader": (R / "results" / f"so101leader_calibrated{suffix}.toml", acc),
}
print(f"Leader arm, {len(logs)} logs in no fit, three poses (`hardware/compare_leader.py`). mrad RMS, five joints.\n")
print("| Values | step moves | random moves | all |\n|---|---|---|---|")
for label, (values, a) in MODELS.items():
    if values is not None and not Path(values).exists():
        continue
    model, delay = rm.load_model(sys.argv[1], str(values) if values else None)
    errs = {"steps": [], "random": []}
    for p in logs:
        pose = Path(p).stem.split("_")[1]
        off = np.array([(int(c) - rm.ZERO[n]) * 2 * np.pi / 4096 for n, c in zip(rm.NAMES, POSES[pose].split(","))])
        L = np.genfromtxt(p, delimiter=",", names=True)
        c = np.column_stack([L[f"command_{n}"] for n in rm.NAMES]) + off
        q = np.column_stack([L[f"angle_{n}"] for n in rm.NAMES]) + off
        e = (rm.replay(model, delay, L["t"], c, q[0], a) - q)[:, :5]
        errs["random" if "random" in p else "steps"].append(e)
    r = lambda es: f"{1000 * np.sqrt(np.mean(np.concatenate(es) ** 2)):.1f}"
    print(f"| {label} | {r(errs['steps'])} | {r(errs['random'])} | {r(errs['steps'] + errs['random'])} |", flush=True)
