"""How closely the real follower repeats the same command file a day apart: whole-arm logs of
2026-12-10 (hardware/logs, so101_arm_*) against the same moves at the mid pose on 2026-12-11
(hardware/logs_arm, hardware/logs_arm2). Angles compared on the first log's time base, five joints.

    python hardware/day_to_day.py > hardware/results/so101_day_to_day.md
"""
from pathlib import Path

import numpy as np

R = Path(__file__).parent
NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]
load = lambda p: np.genfromtxt(p, delimiter=",", names=True)  # noqa: E731
print("The same command file on the real follower a day apart (`hardware/day_to_day.py`). Difference")
print("between the recorded angles, mrad RMS, five joints.\n")
print("| Move | 2026-12-10 against logs_arm | 2026-12-10 against logs_arm2 |\n|---|---|---|")
sq = []
for move in ("steps1", "steps2", "big", "small"):
    a, cells = load(R / "logs" / f"so101_arm_{move}.csv"), []
    for folder in ("logs_arm", "logs_arm2"):
        b = load(R / folder / f"so101_mid_{move}.csv")
        keep = a["t"] <= b["t"][-1]
        e = np.column_stack([np.interp(a["t"][keep], b["t"], b[f"angle_{n}"]) - a[f"angle_{n}"][keep] for n in NAMES])
        sq.append(np.mean(e ** 2))
        cells.append(1000 * np.sqrt(sq[-1]))
    print(f"| {move} | " + " | ".join(f"{x:.1f}" for x in cells) + " |")
print(f"\nOver all {len(sq)} pairs: {1000 * np.sqrt(np.mean(sq)):.1f} mrad.")
