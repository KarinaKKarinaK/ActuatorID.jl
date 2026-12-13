"""The drive gain of each SO-101 servo, read off the load it reports.

A Feetech STS servo reports its drive (PWM duty, -1 to 1) as `load`. Below full drive it
is a fixed gain times the position error the servo sees, the command `delay` ago minus
the angle; the servo reports it with the opposite sign. This fits that gain on the three
empty-arm logs of the mixed fit and writes it for `drive_gain` in `fit_arm`.

    python hardware/drive_gain.py > hardware/results/so101_drive_gain.toml
"""
import os
import tomllib
from pathlib import Path

import numpy as np

ROOT = Path(__file__).parent
NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
LOGS = [ROOT / "logs_arm" / "so101_mid_small.csv", ROOT / "logs_arm" / "so101_mid_big.csv", ROOT / "logs_teleop" / "so101_teleop1.csv"]
VALUES = ROOT / "results" / "so101_calibrated_mixed.toml"
if os.environ.get("LOGS"):  # another arm: LOGS=a.csv,b.csv VALUES=its_fit.toml (for the delays)
    LOGS, VALUES = [Path(p) for p in os.environ["LOGS"].split(",")], Path(os.environ["VALUES"])
delays = {j["name"]: j["delay"] for j in tomllib.load(open(VALUES, "rb"))["joint"]}
print("# drive gain, 1/rad: -load = gain * (command `delay` ago - angle) + offset, below full drive")
print("# fitted by hardware/drive_gain.py on", ", ".join(p.stem for p in LOGS))
for name in NAMES:
    x, y = [], []
    for path in LOGS:
        log = np.genfromtxt(path, delimiter=",", names=True)
        error = np.interp(log["t"] - delays[name], log["t"], log[f"command_{name}"]) - log[f"angle_{name}"]
        keep = np.abs(log[f"load_{name}"]) < 0.95
        x.append(error[keep]); y.append(-log[f"load_{name}"][keep])
    x, y = np.concatenate(x), np.concatenate(y)
    (gain, offset), *_ = np.linalg.lstsq(np.column_stack([x, np.ones_like(x)]), y, rcond=None)
    r2 = 1 - np.var(y - gain * x - offset) / np.var(y)
    print(f'[[joint]]\nname = "{name}"\ndrive_gain = {gain:.6g}\nr2 = {r2:.3f}\n')
