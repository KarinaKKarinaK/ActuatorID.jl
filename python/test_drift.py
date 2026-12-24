"""Drift check and arm presets, without Julia: python test_drift.py"""

import math
import re
import sys
import tomllib

from actuatorid import arms, drift

joints = [
    {"name": "shoulder_pan", "values": {"kp": 18.0, "friction": 0.08, "delay": 0.012, "limit": 2.0, "acceleration": 40.0},
     "stderr": {"kp": 0.5, "friction": 0.005, "delay": 0.004, "limit": math.inf}},
    {"name": "elbow_flex", "values": {"kp": 17.0, "damping": 0.3, "delay": 0.013}, "stderr": {"kp": 0.2, "damping": 0.01, "delay": 0.0005}},
    {"name": "gripper", "values": {"kp": 18.2, "friction": 0.06, "delay": 0.0068}, "stderr": {"kp": 0.01, "friction": 0.0001, "delay": 0.0002}},
]
reference = {"shoulder_pan": {"kp": 17.8, "friction": 0.05, "delay": 0.010, "limit": 3.0, "acceleration": 50.0},
             "elbow_flex": {"kp": 17.0, "damping": 0.0, "delay": 0.005}, "gripper": {"kp": 17.8, "friction": 0.05, "delay": 0.0049}, "wrist_roll": {"kp": 1.0}}
rows = {(r[0], r[1]): r for r in drift.compare(joints, reference)}
assert set(rows) == {("shoulder_pan", k) for k in ("kp", "friction", "delay", "limit", "acceleration")} | {("elbow_flex", k) for k in ("kp", "damping", "delay")} | {("gripper", k) for k in ("kp", "friction", "delay")}
assert abs(rows["shoulder_pan", "kp"][4] - 100 * 0.2 / 17.8) < 1e-9 and rows["shoulder_pan", "kp"][6] is False  # 1%, inside 2 standard errors: noise
assert rows["shoulder_pan", "friction"][6] is True  # +60%, 6 standard errors: drift
assert rows["shoulder_pan", "delay"][6] is False  # +20%, but only 0.5 standard errors: a wide error bar is not drift
assert rows["shoulder_pan", "limit"][6] is None and rows["shoulder_pan", "acceleration"][6] is None  # no finite error bar: not judged
assert rows["elbow_flex", "damping"][4] is None and rows["elbow_flex", "damping"][6] is True  # from 0: no %, still judged
assert rows["elbow_flex", "delay"][6] is True  # +8 ms: drift
assert rows["gripper", "kp"][6] is False and rows["gripper", "delay"][6] is False  # +2%, +1.9 ms: many std. errors, but too small to matter
assert rows["gripper", "friction"][6] is True  # +20%: beyond the 15% floor
assert drift.compare(joints, reference, relative=0.3)[-2][6] is False and drift.compare(joints, reference, delay=0.001)[-1][6] is True  # the floors
assert not drift.compare(joints, reference, k=100)[1][6]  # k widens the band
text = drift.table(drift.compare(joints, reference))
assert re.search(r"^  shoulder_pan  friction +N m +0\.05 +0\.08 +\+60%  drift$", text, re.M) and "drifted: elbow_flex, gripper, shoulder_pan" in text, text
print(text)

# every preset loads, has the same joints as its start file, and links that can move
for name in arms.ARMS:
    links, start = arms.resolve(name)
    with open(links, "rb") as file:
        arm = tomllib.load(file)
    with open(start, "rb") as file:
        first = tomllib.load(file)["joint"]
    assert [j["name"] for j in arm["joint"]] == [j["name"] for j in first], name
    assert all(j["mass"] > 0 and len(j["inertia"]) == 9 and 0 <= j["parent"] <= i for i, j in enumerate(arm["joint"])), name
assert arms.resolve("lekiwi") == arms.resolve("so101") and arms.resolve(None, "dynamixel") == arms.resolve("koch")
assert arms.resolve("my_arm.toml")[0].name == "my_arm.toml"
assert "juliacall" not in sys.modules
print("drift and presets: ok")

# the near-tie note on the acceleration limit, from fit_arm's "finished" (no Julia)
from actuatorid.calibrate import near_tie, parse_acceleration

inf = math.inf
names = ["shoulder_pan", "wrist_flex", "gripper"]
note = near_tie([([inf, inf, inf], 0.0730), ([inf, 40.0, inf], 0.0738)], names)  # 1.1% apart
assert note and "near tie" in note and "of wrist_flex may" in note and "--acceleration none/40/none" in note, note
assert near_tie([([inf, inf, inf], 0.0730), ([40.0] * 3, 0.0760)], names) is None  # 4% apart: a clear choice
assert "--acceleration none " in near_tie([([40.0] * 3, 0.0100), ([inf] * 3, 0.0101)], names)  # best first is not assumed
assert near_tie([([inf] * 3, 0.07)], names) is None and near_tie([], names) is None  # a fixed limit: nothing compared
assert parse_acceleration("fit") == "fit" and parse_acceleration("none") is None and parse_acceleration("40") == 40.0
assert parse_acceleration("none/40/none") == [None, 40.0, None]
assert "juliacall" not in sys.modules
