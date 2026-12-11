"""Fit a real SO-101 log through the Python interface: run with `python python/test_actuatorid.py`."""

from pathlib import Path

import sys

import numpy as np

import actuatorid

assert "juliacall" not in sys.modules, "importing actuatorid must not start Julia"

logs = Path(__file__).parent.parent / "hardware" / "logs"
log = actuatorid.load_log(logs / "so101_wrist_roll_1.csv")
result = actuatorid.fit(log, stiff=True)
assert result["converged"]
assert 0.04 < result["time_constant"] < 0.07, result["time_constant"]
other = actuatorid.load_log(logs / "so101_wrist_roll_2.csv")
predicted = actuatorid.simulate(result, other["t"], other["command"], angle0=other["angle"][0])
error = 1000 * np.sqrt(np.mean((predicted - other["angle"]) ** 2))
assert error < 3, error
print(f"time constant {1000 * result['time_constant']:.1f} ms, unseen log predicted to {error:.2f} mrad")

# the whole arm: the calibration of hardware/calibrate_so101.jl, from Python
root = Path(__file__).parent.parent
names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
offset = (np.array([2047, 1400, 2500, 2047, 2047, 2047]) - np.array([2048, 2048, 2048, 2048, 2048, 1426])) * 2 * np.pi / 4096
arm_logs = []
for move in ("small", "big"):
    data = np.genfromtxt(logs / f"so101_arm_{move}.csv", delimiter=",", names=True)
    arm_logs.append({
        "t": data["t"],
        "commands": np.column_stack([data[f"command_{n}"] for n in names]) + offset,
        "angles": np.column_stack([data[f"angle_{n}"] for n in names]) + offset,
    })
start = [dict(kp=17.8 * p / 16, kv=1.0 * p / 16, damping=0.3, friction=0.05, limit=1.5, delay=0.008, armature=0.028) for p in (16, 32, 32, 16, 16, 16)]
arm = actuatorid.fit_arm(root / "validation" / "data" / "arm" / "arm.toml", arm_logs, start)
worst = 1000 * max(arm["rmse"])
assert arm["converged"] and worst < 20, worst
assert "<joint name=" in arm["mujoco_xml"] and 'name="shoulder_pan"' in arm["mujoco_xml"]
print(f"whole arm: error left {1000 * min(arm['rmse']):.1f} to {worst:.1f} mrad")

# commands held back by 0 and 2 steps
delayed = actuatorid.DelayedCommands([0.0, 0.004], 0.002)
seen = [delayed([k, k]) for k in range(5)]
assert [list(row) for row in seen] == [[0, 0], [1, 0], [2, 0], [3, 1], [4, 2]], seen
delayed.reset()
assert list(delayed([7, 7])) == [7, 7]
print("delayed commands: ok")

# the whole arm simulated from Python with the fitted values follows the log it was fitted on
model = actuatorid.simulate_arm(root / "validation" / "data" / "arm" / "arm.toml", arm["joints"], arm_logs[0]["t"], arm_logs[0]["commands"], arm_logs[0]["angles"][0])
miss = 1000 * float(np.sqrt(np.mean((model - arm_logs[0]["angles"]) ** 2)))
assert model.shape == arm_logs[0]["angles"].shape and miss < 20, miss
from actuatorid import lerobot
assert (lerobot.HERE / "so101.toml").exists() and (lerobot.HERE / "so101_start.toml").exists()
print(f"simulate_arm: {miss:.1f} mrad")
