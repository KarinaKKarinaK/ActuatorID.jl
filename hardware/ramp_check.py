"""The step log played again with the Acceleration register at 0 and at 254 (hardware/logs_ramp_check).

    python hardware/ramp_check.py path/to/so101_new_calib.xml > hardware/results/so101_ramp_check.md
"""
import sys
from pathlib import Path

import numpy as np

R = Path(__file__).parent
sys.path.insert(0, str(R))
import replay_mujoco as rm  # noqa: E402

off = np.array([(int(c) - rm.ZERO[n]) * 2 * np.pi / 4096 for n, c in zip(rm.NAMES, "2047,1400,2500,2047,2047,2047".split(","))])
load = lambda p: np.genfromtxt(p, delimiter=",", names=True)  # noqa: E731
angles = lambda g, t: np.column_stack([np.interp(t, g["t"], g[f"angle_{n}"]) for n in rm.NAMES[:5]])  # noqa: E731
rms = lambda e: 1000 * np.sqrt(np.mean(e ** 2))  # noqa: E731
orig = load(R / "logs_arm2" / "so101_mid_steps1.csv")
models = [rm.load_model(sys.argv[1], str(R / "results" / f"so101_calibrated_mixed{s}.toml")) for s in ("", "_ramp")]
print("Check of the servos' acceleration limit on the real SO-101 (`hardware/ramp_check.py`). The step log")
print("`logs_arm2/so101_mid_steps1` played again on the follower, once with every servo's Acceleration")
print("register at 0 and once at 254. Error in mrad RMS, five joints, MuJoCo replay with the values of")
print("`so101_calibrated_mixed` (no ramp) and `so101_calibrated_mixed_ramp` (ramp at 39 rad/s^2).\n")
print("| Run | Against the original recording | No-ramp model | Ramp model |\n|---|---|---|---|")
runs = {}
for acc in (0, 254):
    g = runs[acc] = load(R / "logs_ramp_check" / f"so101_mid_steps1_acc{acc}.csv")
    c = np.column_stack([g[f"command_{n}"] for n in rm.NAMES]) + off
    q = np.column_stack([g[f"angle_{n}"] for n in rm.NAMES]) + off
    t = g["t"][g["t"] <= orig["t"][-1]]
    cells = [rms(angles(orig, t) - angles(g, t))]
    cells += [rms((rm.replay(m, d, g["t"], c, q[0], a) - q)[:, :5]) for (m, d), a in zip(models, (None, 39.0))]
    print(f"| Acceleration register {acc} | " + " | ".join(f"{x:.1f}" for x in cells) + " |")
t = runs[0]["t"][runs[0]["t"] <= runs[254]["t"][-1]]
print(f"\nThe two runs are {rms(angles(runs[0], t) - angles(runs[254], t)):.1f} mrad apart.")
