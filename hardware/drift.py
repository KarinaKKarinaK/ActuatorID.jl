"""Model error for every run of hardware/drift.sh. The logs hold no wall-clock time, so runs are
placed by the logged motion before them (the sum of the earlier logs' durations).

    python hardware/drift.py path/to/so101_new_calib.xml > hardware/results/so101_drift.md
"""
import glob
import sys
from pathlib import Path

import numpy as np

R = Path(__file__).parent
sys.path.insert(0, str(R))
import replay_mujoco as rm  # noqa: E402

off = np.array([(int(c) - rm.ZERO[n]) * 2 * np.pi / 4096 for n, c in zip(rm.NAMES, "2047,1400,2500,2047,2047,2047".split(","))])
model, delay = rm.load_model(sys.argv[1], str(R / "results" / "so101_calibrated_mixed_ramp.toml"))
began = 0.0  # seconds of logged motion before the run
runs = sorted(glob.glob(str(R / "logs_drift" / "so101_steps1_run*.csv")), key=lambda p: int(p.rsplit("run", 1)[1][:-4]))
print("The same step log played again and again on the follower (`hardware/drift.sh`), scored with")
print("`so101_calibrated_mixed_ramp` and the acceleration limit. Error mrad RMS, five joints.\n")
print("| Run | Seconds of logged motion before the run | Error, mrad |\n|---|---|---|")
for p in runs:
    L = np.genfromtxt(p, delimiter=",", names=True)
    c = np.column_stack([L[f"command_{n}"] for n in rm.NAMES]) + off
    q = np.column_stack([L[f"angle_{n}"] for n in rm.NAMES]) + off
    e = (rm.replay(model, delay, L["t"], c, q[0], 39.0) - q)[:, :5]
    print(f"| {p.rsplit('run', 1)[1][:-4]} | {began:.0f} | {1000 * np.sqrt(np.mean(e ** 2)):.1f} |")
    began += L["t"][-1]
