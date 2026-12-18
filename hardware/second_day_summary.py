"""Mean error of every set of values on the 42 whole-arm logs of the second day.

    python hardware/second_day_summary.py so101_new_calib.xml > hardware/results/so101_second_day_summary.md

Replays the logs of hardware/second_day.sh (hardware/logs_arm and hardware/logs_arm2, three
poses) with each set of values through hardware/replay_mujoco.py and prints the all-joint
error, mrad RMS, averaged over logs. The step-log fits saw none of the 42 logs. The mixed
fits saw two of them (logs_arm/so101_mid_small and so101_mid_big), so the last column
leaves those two out and is the fair one for the mixed rows.
"""
import glob
import subprocess
import sys

import numpy as np

POSES = {"mid": "2047,1400,2500,2047,2047,2047", "high": "2047,1700,2200,2047,2047,2047",
         "side": "2500,1400,2500,2300,2047,2047"}
IN_MIXED_FIT = {"hardware/logs_arm/so101_mid_small.csv", "hardware/logs_arm/so101_mid_big.csv"}
SETS = {
    "Official model": None,
    "ActuatorID.jl, step logs": "so101_calibrated",
    "ActuatorID.jl, mixed": "so101_calibrated_mixed",
    "mujoco.sysid, step logs": "so101_sysid",
    "mujoco.sysid, step logs, given our delays": "so101_sysid_delay",
    "mujoco.sysid, mixed": "so101_sysid_mixed",
    "mujoco.sysid, mixed, given our delays": "so101_sysid_mixed_delay",
    "mujoco.sysid, step logs, fitting its own delay": "so101_sysid_fitdelay",
    "mujoco.sysid, mixed, fitting its own delay": "so101_sysid_mixed_fitdelay",
}


def errors(xml, fitted, pose, logs):
    """All-joint error of every log, mrad RMS, in the order given."""
    extra = [] if fitted is None else ["--fitted", f"hardware/results/{fitted}.toml"]
    out = subprocess.run([sys.executable, "hardware/replay_mujoco.py", xml, *extra, "--pose", pose, *logs],
                         capture_output=True, text=True, check=True).stdout
    return [float(line.split("|")[-2]) for line in out.splitlines()[2:]]


def main():
    xml = sys.argv[1]
    parts = [(POSES[p], sorted(glob.glob(f"hardware/logs_arm/so101_{p}_*.csv")) +
              sorted(glob.glob(f"hardware/logs_arm2/so101_{p}_*.csv"))) for p in POSES]
    logs = [log for _, group in parts for log in group]
    unseen = np.array([log not in IN_MIXED_FIT for log in logs])
    print("Whole-arm step moves of 2026-12-11 replayed in MuJoCo, all joints, mrad RMS, mean over logs")
    print("(`hardware/second_day_summary.py`). Step-log fits: two logs of 2026-12-10. Mixed fits: two")
    print("logs of 2026-12-11 (logs_arm mid_small and mid_big) and teleoperation run 1.\n")
    print(f"| Values from | {len(logs)} logs | {unseen.sum()} logs, without the two in the mixed fits |")
    print("|---|---|---|")
    for name, fitted in SETS.items():
        e = np.concatenate([errors(xml, fitted, pose, group) for pose, group in parts])
        assert len(e) == len(logs)
        print(f"| {name} | {e.mean():.1f} | {e[unseen].mean():.1f} |")


if __name__ == "__main__":
    main()
