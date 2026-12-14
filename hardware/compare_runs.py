"""Real control runs, each tool against ActuatorID.jl in turns in the same session.

    python hardware/compare_runs.py > hardware/results/head_to_head.md

Arms change by about 0.5 mrad from session to session (more on the leader), so only runs of
the same rounds are compared. Commands are designed and played by hardware/sim_to_real_policy.*.
"""
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
PATHS = {"follower": ("policy_launch", "policy_launch_path8"), "leader": ("policy/leader_launch", "policy/leader_launch_path8")}
OURS = "record_small"
# arm, what it is played against, its name in the files, rounds
SESSIONS = [
    ("follower", "`mujoco.sysid`, the same `--record` logs", "mujoco_sysid_record", (24, 25, 26)),
    ("follower", "BAM, published values for this servo", "bam", (21, 22, 23)),
    ("leader", "`mujoco.sysid`, the same `--record` logs", "mujoco_sysid_record", (21, 22, 23)),
]


def errors(folder, name, rounds):
    """Error of every round, mrad, one array per round with one column per joint."""
    path = np.genfromtxt(HERE / folder / "reference.csv", delimiter=",", names=True)
    out = []
    for k in rounds:
        log = np.genfromtxt(HERE / folder / f"real_{name}_{k}.csv", delimiter=",", names=True)
        out.append(1000 * np.column_stack([log[f"angle_{n}"] - np.interp(log["t"], path["t"], path[f"command_{n}"]) for n in NAMES]))
    return out


def rms(e, axis=None):
    return np.sqrt(np.mean(e**2, axis=axis))


if __name__ == "__main__":
    print("Commands designed in MuJoCo with each tool's values, played on the real arm in turns in one session, on two")
    print("paths. Error to the path, mrad RMS (`hardware/compare_runs.py`). ActuatorID.jl is what `actuatorid-calibrate")
    print("--record` wrote, unchanged. `mujoco.sysid` is fitted on the same nine logs, with its own delay. BAM runs in its")
    print("own MuJoCo controller with its acceleration profile, and nothing is fitted to the arm.\n")
    print("| Arm | Path | Commands designed with | " + " | ".join(NAMES) + " | all joints | each round |")
    print("|---|---|---|" + "---|" * (len(NAMES) + 2))
    for arm, label, name, rounds in SESSIONS:
        for number, folder in enumerate(PATHS[arm], 1):
            for what, file in ((label, name), ("**ActuatorID.jl**", OURS)):
                runs = errors(folder, file, rounds)
                every = np.concatenate(runs)
                cells = " | ".join(f"{v:.1f}" for v in rms(every, 0))
                print(f"| {arm} | {number} | {what} | {cells} | {rms(every):.1f} | {', '.join(f'{rms(e):.1f}' for e in runs)} |")
