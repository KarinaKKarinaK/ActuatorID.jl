"""Every set of values replayed in MuJoCo against the same held-out SO-101 logs.

    python hardware/compare_mujoco.py path/to/so101_new_calib.xml > hardware/results/so101_compare_mujoco.md

All joints but the gripper, pooled RMS in mrad. The firmware ramp is LeRobot's Acceleration 254.
"""
import glob
import sys
from pathlib import Path

import numpy as np

R = str(Path(__file__).parent)
sys.path.insert(0, R)
import replay_mujoco as rm
X = sys.argv[1]
POSES = {"mid": "2047,1400,2500,2047,2047,2047", "high": "2047,1700,2200,2047,2047,2047", "side": "2500,1400,2500,2300,2047,2047"}
pose_of = lambda p: "mid" if "teleop" in p or "payload" in p else p.split("so101_")[1].split("_")[0]
SETS = {
    "second day, 21 step logs": sorted(glob.glob(R + "/logs_arm2/so101_*.csv")),
    "hand motion, 5 runs": [R + f"/logs_teleop/so101_teleop{k}.csv" for k in range(2, 7)],
    "250 g payload, 3 logs": [R + f"/logs_payload250/so101_mid_{n}.csv" for n in ("steps2", "random1", "random2")],
}
MODELS = {  # name: (values for empty logs, values for payload logs, acceleration)
    "official MuJoCo model": ("", "", None),
    "mujoco.sysid, given our delays": ("so101_sysid_delay", "so101_sysid_loads_delay", None),
    "mujoco.sysid, own delay": ("so101_sysid_mixed_fitdelay", "so101_sysid_loads_fitdelay", None),
    "ActuatorID 0.13 (no ramp)": ("so101_calibrated_mixed", "so101_calibrated_loads", None),
    "ActuatorID + firmware ramp": ("so101_calibrated_mixed_ramp", "so101_calibrated_loads_ramp", 254 * 100 * 2 * np.pi / 4096),
    "ActuatorID + ramp, stick-slip fit": ("so101_calibrated_mixed_ramp_stickslip", "so101_calibrated_loads_ramp_stickslip", 254 * 100 * 2 * np.pi / 4096),
}
print("| Values | " + " | ".join(SETS) + " |\n|---|" + "---|" * len(SETS))
for label, (empty, loaded, acc) in MODELS.items():
    cells = []
    for name, logs in SETS.items():
        heavy = "payload" in name
        values = loaded if heavy else empty
        model, delay = rm.load_model(X, f"{R}/results/{values}.toml" if values else None, 0.25 if heavy else 0.0)
        err = []
        for p in logs:
            off = np.array([(int(c) - rm.ZERO[n]) * 2 * np.pi / 4096 for n, c in zip(rm.NAMES, POSES[pose_of(p)].split(","))])
            L = np.genfromtxt(p, delimiter=",", names=True); t = L["t"]
            cmd = np.column_stack([L[f"command_{n}"] for n in rm.NAMES]) + off
            ang = np.column_stack([L[f"angle_{n}"] for n in rm.NAMES]) + off
            err.append((rm.replay(model, delay, t, cmd, ang[0], acc) - ang)[:, :5])
        e = np.concatenate(err); cells.append(f"{1000*np.sqrt(np.mean(e**2)):.1f}")
    print(f"| {label} | " + " | ".join(cells) + " |", flush=True)
