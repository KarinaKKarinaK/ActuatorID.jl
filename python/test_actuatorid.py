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

# ranges from one fit: simulated logs of known values, -/+ 2 standard errors hold the truth and narrow with more data
import tempfile
from actuatorid import ranges

arm_toml = root / "validation" / "data" / "arm" / "arm.toml"
true = [dict(kp=17.8 * p / 16, kv=1.0 * p / 16, damping=0.3, friction=0.05, limit=1.5, delay=0.008, armature=0.028) for p in (16, 32, 32, 16, 16, 16)]
rng = np.random.default_rng(1)
sim_logs = []
for _ in range(4):
    t = np.arange(0, 5, 0.01)
    commands = rng.uniform(-0.4, 0.4, size=(5, 6))[t.astype(int)]  # a new target for every joint each second
    angles = actuatorid.simulate_arm(arm_toml, true, t, commands, commands[0])
    sim_logs.append({"t": t, "commands": commands, "angles": angles + rng.normal(0, 0.001, angles.shape)})
near = [{k: 1.05 * v for k, v in joint.items()} for joint in true]
widths = []
for used in (sim_logs[:1], sim_logs):
    spread = ranges.from_fit(actuatorid.fit_arm(arm_toml, used, near, iterations=40)["joints"])
    widths.append(np.array([hi - lo for joint in spread.values() for lo, hi in joint.values()]))
with tempfile.TemporaryDirectory() as folder:
    ranges.save(spread, Path(folder, "r.toml"))
    assert Path(folder, "r.toml").read_text().startswith("# Domain randomization ranges")
    spread = ranges.load(Path(folder, "r.toml"))
inside = [lo <= true[j][k] <= hi for j, joint in enumerate(spread.values()) for k, (lo, hi) in joint.items()]
assert np.mean(inside) >= 0.8, np.mean(inside)  # 88% here against 95% for exact error bars: they run a little narrow
assert np.median(widths[1] / widths[0]) < 0.8, np.median(widths[1] / widths[0])
draw = ranges.sample(spread, np.random.default_rng(0))
assert all(lo <= draw[n][k] <= hi for n, joint in spread.items() for k, (lo, hi) in joint.items())
print(f"ranges: {np.mean(inside):.0%} of true values inside -/+ 2 standard errors, 4 logs narrow them to {np.median(widths[1] / widths[0]):.2f} of 1 log")

# ranges from 3 or more logs: each log fitted alone widens them to the spread between logs.
# White noise first, then the real-world case: noise drifting over 0.1 s and values moving 5% from log to log,
# scored on the values of a new log
fit_all = lambda used, start: actuatorid.fit_arm(arm_toml, used, start, iterations=40, window=10.0)["joints"]
fit_each = lambda used, joints: [fit_all(log, [j["values"] for j in joints]) for log in used]
joints = fit_all(sim_logs, near)
white = ranges.from_logs(joints, fit_each(sim_logs, joints))
inside_white = [lo <= true[j][k] <= hi for j, joint in enumerate(white.values()) for k, (lo, hi) in joint.items() if k in true[0]]
assert np.mean(inside_white) >= np.mean(inside), (np.mean(inside_white), np.mean(inside))

drift = lambda: [{k: v * (1 + 0.05 * rng.normal()) for k, v in joint.items()} for joint in true]
phi = np.exp(-0.01 / 0.1)
drift_logs = []
for _ in range(4):
    t = np.arange(0, 5, 0.01)
    commands = rng.uniform(-0.4, 0.4, size=(5, 6))[t.astype(int)]
    angles = actuatorid.simulate_arm(arm_toml, drift(), t, commands, commands[0])
    noise = np.zeros(angles.shape)
    noise[0] = rng.normal(0, 0.001, 6)
    for i in range(1, len(t)):
        noise[i] = phi * noise[i - 1] + rng.normal(0, 0.001 * np.sqrt(1 - phi**2), 6)
    drift_logs.append({"t": t, "commands": commands, "angles": angles + noise})
joints = fit_all(drift_logs, near)
old, new = ranges.from_fit(joints), ranges.from_logs(joints, fit_each(drift_logs, joints))
fresh = drift()
held = lambda spread: np.mean([lo <= fresh[j][k] <= hi for j, joint in enumerate(spread.values()) for k, (lo, hi) in joint.items() if k in true[0]])
width = lambda spread: np.array([hi - lo for joint in spread.values() for k, (lo, hi) in joint.items() if k in true[0]])
ratio = np.median((width(new) / width(old))[width(old) > 0])
assert held(new) >= held(old) + 0.05 and held(new) >= 0.85 and ratio < 2, (held(old), held(new), ratio)
try:
    ranges.from_logs(joints, [joints, joints])
    raise AssertionError("two logs should be refused")
except ValueError:
    pass
print(f"ranges per log: white noise {np.mean(inside_white):.0%} inside (stderr alone {np.mean(inside):.0%}); "
      f"drifting {held(new):.0%} of a new log's values against {held(old):.0%}, median width {ratio:.2f} of stderr alone")

# every arm preset runs a short simulation from its starting values, and holds still when commanded to stay
import tomllib
from actuatorid import arms
for name in arms.ARMS:
    links, start = arms.resolve(name)
    with open(start, "rb") as file:
        first = tomllib.load(file)["joint"]
    t = np.arange(0, 1.0, 0.005)
    commands = np.tile(np.linspace(-0.1, 0.1, len(first)), (len(t), 1))
    commands[len(t) // 2:] += 0.1
    angles = actuatorid.simulate_arm(links, first, t, commands)
    assert angles.shape == commands.shape and np.isfinite(angles).all(), name
    assert np.abs(angles[-1] - commands[-1]).max() < 0.1, (name, angles[-1] - commands[-1])
print("arm presets simulate:", ", ".join(arms.ARMS))

# Hub (teleop) input: calibrate starts at library:sts3215-community with a prior toward it, its weight chosen on the
# last fitted log only. Logs simulated from the community values: the start stays the community values, the weight
# is one of the tried ones.
from types import SimpleNamespace

from actuatorid import calibrate
from actuatorid.sim import load_values

community = load_values("library:sts3215-community")
so101 = Path(calibrate.__file__).parent / "so101.toml"
rng = np.random.default_rng(3)
t = np.arange(0, 3.0, 1 / 30)
teleop_logs = []
for _ in range(2):
    commands = np.cumsum(rng.normal(0, 0.02, (len(t), 6)), axis=0)
    angles = actuatorid.simulate_arm(so101, list(community.values()), t, commands)
    teleop_logs.append({"t": t, "commands": commands, "angles": angles})
args = SimpleNamespace(arm=so101, acceleration="none", joint_names=list(community), teleop=True)
neutral = [dict(kp=17.8, kv=1.0, damping=0.3, friction=0.05, limit=1.5, delay=0.008, armature=0.028)] * 6
chosen_start, prior = calibrate.teleop_start(args, teleop_logs, neutral)
assert prior in calibrate.PRIORS, prior
assert chosen_start[0]["kp"] == community["shoulder_pan"]["kp"] and "acceleration" not in chosen_start[0]
args.joint_names = ["a"] * 6  # another arm: its own start, no prior
assert calibrate.teleop_start(args, teleop_logs, neutral) == (neutral, 0.0)
print("teleop start: community values, prior", prior)
koch = load_values("library:koch-community")  # Koch Hub data (--servos dynamixel): library:koch-community
koch_args = SimpleNamespace(arm=Path(calibrate.__file__).parent / "koch.toml", acceleration="none", joint_names=list(koch),
                            teleop=True, servos="dynamixel")
koch_logs = [{"t": t, "commands": log["commands"], "angles": actuatorid.simulate_arm(koch_args.arm, list(koch.values()), t, log["commands"])}
             for log in teleop_logs]
koch_start, koch_prior = calibrate.teleop_start(koch_args, koch_logs, neutral)
assert koch_prior in calibrate.PRIORS, koch_prior
assert koch_start[0]["kp"] == koch["base_rotation"]["kp"] and "acceleration" not in koch_start[0]
print("teleop start, Koch: koch-community values, prior", koch_prior)
