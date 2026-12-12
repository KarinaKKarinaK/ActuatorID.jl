"""Both tools fitted on the same six logs, scored on the same held-out logs, in MuJoCo.

    python hardware/compare_6logs.py so101_new_calib.xml > hardware/results/compare_6logs.md

The six logs and the held-out logs are those of hardware/more_logs.jl: on the follower the
second day's logs and five teleoperation runs, on the leader its campaign logs in no fit.
"""
import glob
import sys
from pathlib import Path

import numpy as np

R = Path(__file__).parent
sys.path.insert(0, str(R))
import replay_mujoco as rm  # noqa: E402

POSES = {"mid": [2047, 1400, 2500, 2047, 2047, 2047], "high": [2047, 1700, 2200, 2047, 2047, 2047], "side": [2500, 1400, 2500, 2300, 2047, 2047]}
LEADER_SIX = {f"so101leader_{m}.csv" for m in ("mid_small", "mid_big", "mid_random1", "high_big", "side_big", "high_random1")}
ARMS = {
    "follower": (sorted(glob.glob(str(R / "logs_arm2" / "*.csv"))) + [str(R / "logs_teleop" / f"so101_teleop{k}.csv") for k in range(2, 7)],
                 {"official MuJoCo model": (None, None),
                  "mujoco.sysid, six logs": ("so101_sysid_fitdelay_6logs", None),
                  "ActuatorID.jl, six logs": ("so101_calibrated_6logs_ramp", 254 * 100 * 2 * np.pi / 4096)}),
    "leader": ([p for p in sorted(glob.glob(str(R / "logs_leader" / "so101leader_*.csv"))) if Path(p).name not in LEADER_SIX],
               {"official MuJoCo model": (None, None),
                "mujoco.sysid, six logs": ("so101leader_sysid_fitdelay_6logs", None),
                "ActuatorID.jl, six logs": ("so101leader_calibrated_6logs", None)}),
}
print("Both tools fitted on the same six logs over three poses, scored in MuJoCo on the same")
print("held-out logs (`hardware/compare_6logs.py`). mrad RMS, five joints.\n")
print("| Arm | Held-out logs | Official model | mujoco.sysid, six logs | ActuatorID.jl, six logs |\n|---|---|---|---|---|")
for arm, (logs, models) in ARMS.items():
    cells = []
    for values, acc in models.values():
        path = R / "results" / f"{values}.toml" if values else None
        if path is not None and not path.exists():
            cells.append("not fitted yet")
            continue
        model, delay = rm.load_model(sys.argv[1], str(path) if path else None)
        errors = []
        for p in logs:
            pose = "mid" if "teleop" in p else Path(p).stem.split("_")[1]
            off = (np.array(POSES[pose]) - np.array([rm.ZERO[n] for n in rm.NAMES])) * 2 * np.pi / 4096
            L = np.genfromtxt(p, delimiter=",", names=True)
            c = np.column_stack([L[f"command_{n}"] for n in rm.NAMES]) + off
            q = np.column_stack([L[f"angle_{n}"] for n in rm.NAMES]) + off
            errors.append((rm.replay(model, delay, L["t"], c, q[0], acc) - q)[:, :5])
        cells.append(f"{1000 * np.sqrt(np.mean(np.concatenate(errors) ** 2)):.1f}")
    print(f"| {arm} | {len(logs)} | " + " | ".join(cells) + " |", flush=True)
