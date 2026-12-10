"""Summarise what the servos reported about themselves in hardware/logs_telemetry.

    python hardware/telemetry_summary.py > hardware/results/so101_telemetry.md

The speed is the servo's own reading, so its top value and its steepest rise are a
check on the top speed and acceleration that the fit finds from positions alone.
Needs `numpy`.
"""

import csv
from pathlib import Path

import numpy as np

folder = Path(__file__).parent / "logs_telemetry"
print("What the servos reported during the big step and random moves\n")
print("| Joint | Top speed, rad/s | Steepest rise of speed over 50 ms, rad/s² | Largest load, % of full drive | Largest current, A | Supply voltage, V |")
print("|---|---|---|---|---|---|")
for joint in ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]:
    top = rise = load = current = 0.0
    volts = []
    for move in ("big1", "big2", "random1", "random2"):
        with open(folder / f"so101_{joint}_{move}.csv") as file:
            rows = list(csv.DictReader(file))
        column = lambda name: np.array([float(row[name]) for row in rows])
        t, speed = column("t"), column("speed")
        top = max(top, np.abs(speed).max())
        rise = max(rise, np.abs((speed[9:] - speed[:-9]) / (t[9:] - t[:-9])).max())
        load = max(load, np.abs(column("load")).max())
        current = max(current, np.abs(column("current")).max())
        volts += list(column("voltage"))
    print(f"| {joint} | {top:.2f} | {rise:.1f} | {100 * load:.0f} | {current:.2f} | {min(volts):.1f} to {max(volts):.1f} |")
