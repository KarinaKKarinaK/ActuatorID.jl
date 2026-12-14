"""The fits of hardware/tool_fits.jl against mujoco.sysid, in MuJoCo, on logs in no fit.

    python hardware/compare_tool_fits.py so101_new_calib.xml > hardware/results/tool_fits.md
"""
import sys
import tomllib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
sys.path.insert(0, str(HERE))
import replay_mujoco as rm  # noqa: E402

POSES = {"mid": [2047, 1400, 2500, 2047, 2047, 2047], "high": [2047, 1700, 2200, 2047, 2047, 2047], "side": [2500, 1400, 2500, 2300, 2047, 2047]}
FOLLOWER = sorted((HERE / "logs_arm2").glob("*.csv")) + [HERE / "logs_teleop" / f"so101_teleop{k}.csv" for k in range(2, 7)]
LEADER = [HERE / "logs_leader2" / f"so101leader_{m}.csv" for m in ("mid_bigrandom2", "side_bigrandom3", "high_bigrandom2", "mid_smallrandom4")]
ROWS = [
    ("follower", "official model", None, FOLLOWER),
    ("follower", "`mujoco.sysid`, six logs", "so101_sysid_fitdelay_6logs", FOLLOWER),
    ("follower", "CMA-ES in MuJoCo as PACE does it, the same six logs, 25 minutes", "so101_cma_es_6logs", FOLLOWER),
    ("follower", "ActuatorID.jl, the same six logs", "so101_fit_6logs", FOLLOWER),
    ("follower", "`mujoco.sysid`, the logs of `--record`", "so101_sysid_record_small", FOLLOWER),
    ("follower", "ActuatorID.jl, `--record`", "so101_record_small", FOLLOWER),
    ("leader", "official model", None, LEADER),
    ("leader", "`mujoco.sysid`, six logs", "so101leader_sysid_fitdelay_2nd_day", LEADER),
    ("leader", "ActuatorID.jl, the same six logs", "so101leader_fit_2nd_day", LEADER),
]


def score(row):
    arm, label, values, logs = row
    path = values and str(HERE / "results" / f"{values}.toml")
    limit = None
    if path:
        with open(path, "rb") as file:
            limits = np.array([joint.get("acceleration", np.inf) for joint in tomllib.load(file)["joint"]])
        limit = limits if np.isfinite(limits).any() else None
    model, delay = rm.load_model(sys.argv[1], path)
    errors = []
    for log_path in logs:
        pose = "mid" if "teleop" in log_path.stem else log_path.stem.split("_")[1]
        offset = (np.array(POSES[pose]) - np.array([rm.ZERO[n] for n in rm.NAMES])) * 2 * np.pi / 4096
        log = np.genfromtxt(log_path, delimiter=",", names=True)
        commands, angles = (np.column_stack([log[f"{kind}_{n}"] for n in rm.NAMES]) + offset for kind in ("command", "angle"))
        errors.append(rm.replay(model, delay, log["t"], commands, angles[0], limit) - angles)
    errors = 1000 * np.concatenate(errors)[:, :5]
    cells = " | ".join(f"{v:.1f}" for v in np.sqrt(np.mean(errors**2, axis=0)))
    return f"| {arm} | {label} | {cells} | {np.sqrt(np.mean(errors**2)):.1f} |"


if __name__ == "__main__":
    print("What `actuatorid-calibrate` fits (`hardware/tool_fits.jl`), in MuJoCo, on logs in no fit:")
    print(f"{len(FOLLOWER)} of the follower, {len(LEADER)} of the leader. mrad RMS.\n")
    print("| Arm | Values | " + " | ".join(rm.NAMES[:5]) + " | five joints |")
    print("|---|---|" + "---|" * 6)
    with ProcessPoolExecutor() as pool:
        print("\n".join(pool.map(score, ROWS)))
