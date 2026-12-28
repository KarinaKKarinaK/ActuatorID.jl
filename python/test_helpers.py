"""Helpers for any sim-to-real project: an arm from its MJCF, compare a real log with a simulated one, the Servos step loop.

    python python/test_helpers.py

Needs mujoco and numpy, not Julia.
"""

import doctest
import os
import subprocess
import sys
import tempfile
import tomllib
from pathlib import Path

import mujoco
import numpy as np

from actuatorid import arms, compare, ranges, sim
from actuatorid.export import load_ranges, sample

for module in (arms, compare, sim):
    failed, _ = doctest.testmod(module)
    assert failed == 0, module.__name__
print("doctests: ok")

# a three-joint arm that is not an SO-101: a base turning about z, a shoulder and an elbow about y, a fixed body on the
# forearm (merged into it), and a free-swinging finger with no actuator (held still, so merged too)
ARM = """<mujoco><option timestep="0.002"/><worldbody>
<body name="base" pos="0 0 0.05"><joint name="turn" axis="0 0 1"/><geom type="cylinder" size="0.04 0.02" mass="0.3"/>
 <body name="upper" pos="0 0 0.04"><joint name="shoulder" axis="0 1 0"/><geom type="capsule" fromto="0 0 0 0 0 0.15" size="0.02" mass="0.2"/>
  <body name="fore" pos="0 0 0.15"><joint name="elbow" axis="0 1 0"/><geom type="capsule" fromto="0 0 0 0.12 0 0" size="0.015" mass="0.1"/>
   <body name="camera" pos="0.12 0 0" quat="0.7071 0 0.7071 0"><geom type="box" size="0.01 0.01 0.01" mass="0.05"/></body>
   <body name="finger" pos="0.12 0 0"><joint name="finger" axis="0 0 1"/><geom type="box" size="0.005 0.005 0.02" mass="0.01"/></body>
  </body>
 </body>
</body></worldbody>
<actuator><position joint="turn" kp="5"/><position joint="shoulder" kp="5"/><position joint="elbow" kp="5"/></actuator></mujoco>"""

folder = Path(tempfile.mkdtemp())
xml = folder / "arm.xml"
xml.write_text(ARM)
arm, start = arms.from_mjcf(xml, folder / "arm.toml")
links = tomllib.load(open(arm, "rb"))["joint"]
assert [j["name"] for j in links] == ["turn", "shoulder", "elbow"] and [j["parent"] for j in links] == [0, 1, 2], links
assert np.allclose(links[1]["position"], [0, 0, 0.04]) and np.allclose(links[2]["position"], [0, 0, 0.15])
assert np.isclose(links[2]["mass"], 0.16), links[2]["mass"]  # forearm, camera and the undriven finger
model = mujoco.MjModel.from_xml_string(ARM)
fore = [model.body(n) for n in ("fore", "camera", "finger")]
com = sum(b.mass[0] * b.ipos for b in fore[:1]) + sum(b.mass[0] * (np.array([0.12, 0, 0]) + 0 * b.ipos) for b in fore[1:])
assert np.allclose(links[2]["com"], com / 0.16, atol=1e-6), (links[2]["com"], com / 0.16)
assert [j["name"] for j in tomllib.load(open(start, "rb"))["joint"]] == ["turn", "shoulder", "elbow"]
assert [j["name"] for j in tomllib.load(open(arms.from_mjcf(xml, folder / "two.toml", names=["elbow", "turn"])[0], "rb"))["joint"]] == ["turn", "elbow"]
for bad, said in ((["nope"], "no joint nope"),):
    try:
        arms.from_mjcf(xml, folder / "bad.toml", names=bad)
        raise AssertionError("no error")
    except ValueError as problem:
        assert said in str(problem), problem
resolved = arms.resolve(str(xml))
assert resolved[0].name == "arm.toml" and resolved[1].name == "start.toml" and resolved[0].read_text() == arm.read_text()
assert arms.resolve("koch")[0].name == "koch.toml" and arms.resolve("my.toml")[0] == Path("my.toml")
print("from_mjcf: ok")

# compare: a real log 25 ms behind the simulation, shoulder sign flipped, elbow zero 4 deg off, turn moving 0.6 as far
t = np.arange(0, 6, 0.005)
moves = np.column_stack([0.4 * np.sin(1.3 * t), 0.3 * np.sin(2.1 * t + 0.5), 0.5 * np.sin(0.9 * t) ** 2])
late = np.column_stack([np.interp(t - 0.025, t, m) for m in moves.T])
real = late * [0.6, -1, 1] + [0, 0, np.radians(4)]
result = compare.compare({"t": t, "angles": real}, {"t": t, "angles": moves}, ["turn", "shoulder", "elbow"])
assert abs(result["lag"] - 0.025) < 0.003, result["lag"]
turn, shoulder, elbow = result["rows"]
assert turn["flags"] == ["scale x0.60"] and shoulder["flags"] == ["sign flipped"], (turn, shoulder)
assert elbow["flags"] == ["zero off by +4.0 deg"] and abs(np.degrees(elbow["offset"]) - 4) < 0.05 and abs(elbow["gain"] - 1) < 0.01, elbow
assert all(abs(r["lag"] - 0.025) < 0.003 for r in result["rows"]), result["rows"]
same = compare.compare({"t": t, "angles": late}, {"t": t, "angles": moves}, ["turn", "shoulder", "elbow"])
assert not any(r["flags"] for r in same["rows"]) and max(r["rms"] for r in same["rows"]) < 1e-3, same
assert all(r["rms_raw"] > 5 * r["rms"] for r in same["rows"]), same  # lining up takes out the lag
# a sim sampled at another rate and starting later still lines up
ts = np.arange(0.5, 6, 0.002)
other = np.column_stack([np.interp(ts, t, m) for m in moves.T])
assert abs(compare.compare({"t": t, "angles": late}, {"t": ts, "angles": other}, ["a", "b", "c"])["lag"] - 0.025) < 0.003
print("compare: ok")


def write(path, times, names, angles, commands=None):
    columns = ["t"] + ([f"command_{n}" for n in names] if commands is not None else []) + [f"angle_{n}" for n in names]
    rows = np.column_stack([times] + ([commands] if commands is not None else []) + [angles])
    np.savetxt(path, rows, delimiter=",", header=",".join(columns), comments="", fmt="%.6f")


names = ["turn", "shoulder", "elbow"]
write(folder / "real.csv", t, names, real)
write(folder / "sim.csv", t, names, moves)
environment = {**os.environ, "PYTHONPATH": str(Path(__file__).parent)}
done = subprocess.run([sys.executable, "-m", "actuatorid.cli", "compare", str(folder / "real.csv"), str(folder / "sim.csv")],
                      capture_output=True, text=True, env=environment)
assert done.returncode == 1 and "sign flipped" in done.stdout and "zero off by +4.0 deg" in done.stdout and "check: turn, shoulder, elbow" in done.stdout, done

# --model: replay the real log's commands in a model. The "real" arm is the model itself with its elbow zero 3 deg off
commands = np.column_stack([0.3 * np.sin(1.1 * t), 0.2 * np.sin(1.7 * t), 0.3 + 0.2 * np.sin(0.8 * t)])
truth = sim.replay(model, names, t, commands, commands[0])
write(folder / "replayed.csv", t, names, truth + [0, 0, np.radians(3)], commands)
done = subprocess.run([sys.executable, "-m", "actuatorid.cli", "compare", str(folder / "replayed.csv"), "--model", str(xml)],
                      capture_output=True, text=True, env=environment)
assert done.returncode == 1 and "zero off by +3.0 deg" in done.stdout and "check: elbow" in done.stdout, done
write(folder / "replayed.csv", t, names, truth, commands)
done = subprocess.run([sys.executable, "-m", "actuatorid.cli", "compare", str(folder / "replayed.csv"), "--model", str(xml)],
                      capture_output=True, text=True, env=environment)
assert done.returncode == 0 and "no zero, sign or scale error found" in done.stdout, done
print("actuatorid compare: ok")

# Servos: the same run with the delay in MuJoCo's actuator buffer (calibrated_model) and in DelayedCommands (a plain model)
values = {n: {"kp": 6.0, "kv": 0.3, "damping": 0.05, "friction": 0.01, "limit": 2.0, "armature": 0.01, "delay": 0.02, "acceleration": 30.0}
          for n in names}
values["elbow"]["acceleration"] = float("inf")
target = np.array([0.4, -0.3, 0.5])


def run(model):
    data = mujoco.MjData(model)
    servos = sim.Servos(model, values)
    servos.reset(data)
    out = []
    for _ in range(600):
        servos(data, target)
        mujoco.mj_step(model, data)
        out.append(data.qpos[servos.address].copy())
    return servos, np.array(out)


plain, plain_path = run(mujoco.MjModel.from_xml_string(ARM))
spec = mujoco.MjSpec.from_string(ARM)
sim.apply_values(spec, values)
native, native_path = run(spec.compile())
assert plain.delays == [0.02] * 3 and native.delays == [0.0] * 3, (plain.delays, native.delays)
assert np.abs(plain_path - native_path).max() < 2e-3, np.abs(plain_path - native_path).max()
assert np.abs(plain_path[-1] - target).max() < 0.03, plain_path[-1]  # the elbow sags a little under gravity at kp 6
# the ramp: with 30 rad/s^2 the turn joint is still far from its target after 0.1 s, the elbow (no limit) is not
assert abs(plain_path[50, 0]) < 0.2 < abs(plain_path[50, 2]), plain_path[50]
# a new draw at reset, for domain randomization
model = mujoco.MjModel.from_xml_string(ARM)
servos = sim.Servos(model, values)
spread = {n: {k: (v * 0.5, v * 1.5) if np.isfinite(v) else (v, v) for k, v in values[n].items()} for n in names}
servos.reset(mujoco.MjData(model), values=ranges.sample(spread, np.random.default_rng(1)))
assert 3.0 <= model.actuator_gainprm[0, 0] <= 9.0 and model.actuator_gainprm[0, 0] != 6.0
assert sim.Servos(mujoco.MjModel.from_xml_string(ARM), {**values, "gripper": values["turn"]}).names == names  # joints the model lacks are skipped
try:
    sim.Servos(mujoco.MjModel.from_xml_string(ARM), sample(load_ranges()))
    raise AssertionError("no error")
except ValueError as problem:
    assert "no joint of the values" in str(problem), problem
print("Servos: ok")
