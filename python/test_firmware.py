"""The firmware-emulating model from Python: run with `python python/test_firmware.py` (starts Julia)."""

import contextlib
import io
import os
import sys
import tempfile
from pathlib import Path

import numpy as np

import actuatorid
from actuatorid import calibrate, sim
from actuatorid.export import isaaclab

root = Path(__file__).parent.parent
package = root / "python" / "actuatorid"
folder = tempfile.mkdtemp()


def refused(argv):
    """The parser's message for `argv`, which must be refused before anything runs."""
    err = io.StringIO()
    with contextlib.redirect_stderr(err):
        try:
            calibrate.main(argv)
        except SystemExit as stop:
            assert stop.code == 2, stop.code
            return err.getvalue()
    raise AssertionError(f"{argv} was accepted")


# the command line refuses what the firmware model cannot do, before Julia starts
assert "calibrated MuJoCo model" in refused(["a.csv", "b.csv", "--out", "x", "--actuator", "firmware", "--model", "so101.xml"])
assert "Feetech" in refused(["a.csv", "b.csv", "--out", "x", "--actuator", "firmware", "--servos", "dynamixel"])
assert "--registers goes with" in refused(["a.csv", "b.csv", "--out", "x", "--registers", "r.toml"])
assert "from the registers" in refused(["a.csv", "b.csv", "--out", "x", "--actuator", "firmware", "--acceleration", "40"])
assert "juliacall" not in sys.modules, "the argument checks must not start Julia"

names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
data = np.genfromtxt(root / "hardware" / "logs_2026_12_15" / "follower_registers" / "follower_p_half.csv", delimiter=",", names=True)
keep = data["t"] - data["t"][0] < 1.5
offset = (np.array([2047, 1400, 2500, 2047, 2047, 2047]) - np.array([2048, 2048, 2048, 2048, 2048, 1426])) * 2 * np.pi / 4096
log = {"t": data["t"][keep] - data["t"][0], "commands": np.column_stack([data[f"command_{n}"][keep] for n in names]) + offset,
       "angles": np.column_stack([data[f"angle_{n}"][keep] for n in names]) + offset,
       "volts": np.column_stack([data[f"voltage_{n}"][keep] for n in names])}
start = [{k: v for k, v in j.items() if k != "name"} for j in sim.load_values(package / "so101_start.toml").values()]

# simulate, a short fit, and a values file that round-trips
joints = [{"tau": 3.0, "kemf": s["kv"], "damping": s["damping"], "friction": s["friction"], "limit": s["limit"], "delay": s["delay"],
           "armature": s["armature"]} for s in start]
half = {"P": [8, 16, 16, 8, 8, 8]}
angles = actuatorid.simulate_firmware(package / "so101.toml", joints, log["t"], log["commands"], log["angles"][0], registers=half, volts=log["volts"])
assert angles.shape == log["angles"].shape and np.isfinite(angles).all()
stock = actuatorid.simulate_firmware(package / "so101.toml", joints, log["t"], log["commands"], log["angles"][0], volts=log["volts"])
assert np.abs(angles - stock).max() > 1e-4, "the registers must change the motion"

result = actuatorid.fit_firmware(package / "so101.toml", [log], start, registers=half, iterations=2)
assert len(result["joints"]) == 6 and all(np.isfinite(result["rmse"])), result["rmse"]
assert result["registers"]["P"] == [8, 16, 16, 8, 8, 8] and result["registers"]["D"] == [32] * 6
path = os.path.join(folder, "fw.toml")
actuatorid.save_firmware(result, path)
back = actuatorid.load_firmware(path)
assert back["registers"] == result["registers"]
assert all(abs(a["values"][k] - b["values"][k]) <= 1e-9 * abs(a["values"][k]) for a, b in zip(back["joints"], result["joints"]) for k in a["values"])

# no export: a firmware values file is refused with the reason
for attempt in (lambda: sim.load_values(path), lambda: isaaclab(path)):
    try:
        attempt()
    except ValueError as problem:
        assert "no faithful MuJoCo" in str(problem), problem
    else:
        raise AssertionError("a firmware values file was exported")
print(f"firmware model from Python: fit rmse {1000 * np.sqrt(np.mean(np.square(result['rmse']))):.2f} mrad, values file round trip ok")
