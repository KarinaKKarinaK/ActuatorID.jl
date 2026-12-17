"""Do fitted actuator values predict the motor's own drive signal, which no fit has seen?

    python hardware/drive_check.py hardware/results/so101_calibrated.toml hardware/results/so101_calibrated_loads.toml \
        hardware/results/so101_sysid_delay.toml > hardware/results/so101_drive_check.md

The whole-arm logs recorded with `--full` hold the drive each servo reports ("load", a
fraction of full drive). A position actuator with gains kp and kv and a force range
predicts it from the measured angle and speed alone: clamp(kp * (command - angle) -
kv * speed) / forcerange. Prints, per joint, how far that is from the measured drive
(RMS, in fractions of full drive) over the 21 logs of hardware/logs_arm, and the gain
of drive against position error that each set of values implies, next to the one
measured on samples at rest. Needs `numpy`, and Python 3.11 or newer.
"""

import glob
import sys
import tomllib

import numpy as np

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
logs = [np.genfromtxt(path, delimiter=",", names=True) for path in sorted(glob.glob("hardware/logs_arm/so101_*.csv"))]

# drive per radian of position error, measured where the joint has been at rest for 0.1 s
measured = {}
for name in NAMES:
    error, drive = [], []
    for log in logs:
        angle, command = log[f"angle_{name}"], log[f"command_{name}"]
        still = np.array([np.ptp(angle[max(0, i - 18) : i + 1]) < 0.002 and np.ptp(command[max(0, i - 18) : i + 1]) == 0 for i in range(len(angle))])
        still &= np.abs(command - angle) < 0.05
        error.append((command - angle)[still]); drive.append(-log[f"load_{name}"][still])
    measured[name] = np.polyfit(np.concatenate(error), np.concatenate(drive), 1)[0]

print("| Joint | Drive per rad, measured at rest | " + " | ".join(f"{path.split('/')[-1]}: drive per rad, error of predicted drive" for path in sys.argv[1:]) + " |")
print("|---|---|" + "---|" * len(sys.argv[1:]))
table = {name: [] for name in NAMES}
for path in sys.argv[1:]:
    with open(path, "rb") as file:
        joints = {joint["name"]: joint for joint in tomllib.load(file)["joint"]}
    for name in NAMES:
        j = joints[name]
        miss = []
        for log in logs:
            t = log["t"]
            command = np.interp(t - j["delay"], t, log[f"command_{name}"])
            wanted = j["kp"] * (command - log[f"angle_{name}"]) - j["kv"] * log[f"speed_{name}"]
            miss.append(np.clip(wanted, -j["limit"], j["limit"]) / j["limit"] + log[f"load_{name}"])
        table[name].append(f"{j['kp'] / j['limit']:.1f}, {np.sqrt(np.mean(np.concatenate(miss) ** 2)):.2f}")
for name in NAMES:
    print(f"| {name} | {measured[name]:.1f} | " + " | ".join(table[name]) + " |")
