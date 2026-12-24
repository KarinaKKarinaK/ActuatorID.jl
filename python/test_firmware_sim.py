"""The firmware model in MuJoCo (actuatorid.sim.firmware_controller) against simulate_firmware:
run with `python python/test_firmware_sim.py` (needs mujoco; starts Julia)."""

import contextlib
import io
import os
import sys
import tempfile

import mujoco
import numpy as np

import actuatorid
from actuatorid import export
from actuatorid.sim import firmware_controller

folder = tempfile.mkdtemp()

# Two hinges about the vertical axis, each on the world, so gravity does no work and the joints do not
# couple: the same bodies for simulate_firmware's rigid-body model and for MuJoCo. Euler at 1 ms with
# implicit joint damping is the semi-implicit step simulate_firmware takes.
arm = os.path.join(folder, "two_hinges.toml")
with open(arm, "w") as file:
    file.write("gravity = [0, 0, -9.81]\n")
    for name, x in (("a", 0.0), ("b", 0.2)):
        file.write(f'\n[[joint]]\nname = "{name}"\nparent = 0\nposition = [{x}, 0.0, 0.0]\nrotation = [1, 0, 0, 0, 1, 0, 0, 0, 1]\n'
                   "axis = [0, 0, 1]\nmass = 0.1\ncom = [0.03, 0.0, 0.0]\ninertia = [1e-5, 0, 0, 0, 1e-5, 0, 0, 0, 2e-5]\n")
XML = """<mujoco><option timestep="0.001" integrator="Euler"/><worldbody>
  <body name="a"><joint name="a" axis="0 0 1"/><inertial pos="0.03 0 0" mass="0.1" diaginertia="1e-5 1e-5 2e-5"/></body>
  <body name="b" pos="0.2 0 0"><joint name="b" axis="0 0 1"/><inertial pos="0.03 0 0" mass="0.1" diaginertia="1e-5 1e-5 2e-5"/></body>
</worldbody><actuator><position name="a" joint="a" kp="10"/><position name="b" joint="b" kp="10"/></actuator></mujoco>"""

# different registers per joint: P, torque limit, ramp or none, a delay of 3.5 ticks or 10
joints = [{"name": "a", "values": {"tau": 3.0, "kemf": 0.5, "damping": 0.3, "friction": 0.0, "limit": 2.5, "delay": 0.0035, "armature": 0.02}},
          {"name": "b", "values": {"tau": 2.0, "kemf": 0.3, "damping": 0.2, "friction": 0.0, "limit": 1.8, "delay": 0.01, "armature": 0.03}}]
registers = {"P": [16, 32], "D": [32, 16], "I": [0, 0], "bias": [16, 8], "dead_cw": [1, 2], "dead_ccw": [1, 0], "torque_limit": [1000, 500],
             "acceleration": [39.0, float("inf")], "d_period": 10}
fitted = {"joints": joints, "registers": registers}
t = np.arange(1201) * 0.001
commands = np.column_stack([np.select([t < 0.05, t < 0.5, t < 0.9], [0.0, 0.3, -0.2], -0.19),
                            np.select([t < 0.1, t < 0.6], [0.0, -0.25], 0.05)])
reference = actuatorid.simulate_firmware(arm, joints, t, commands, np.zeros(2), registers=registers)


def run(values):
    model = mujoco.MjModel.from_xml_string(XML)
    data = mujoco.MjData(model)
    control = firmware_controller(model, values)
    angles = np.zeros_like(commands)
    for k in range(len(t)):
        angles[k] = data.qpos[:2]
        control(data, commands[k])
        mujoco.mj_step(model, data)
    return angles


angles = run(fitted)
gap = np.abs(angles - reference).max()
# 1 count is 1.5 mrad, so any count decided differently would show; the motor never saturates here
assert gap < 1e-9, gap
assert np.abs(angles[-1] - commands[-1]).max() < 5 / (4096 / (2 * np.pi))

# the same from the values file, and at a 0.5 ms timestep (the loop then ticks every other step)
path = os.path.join(folder, "two.toml")
actuatorid.save_firmware({**fitted, "joints": [{"name": j["name"], "values": dict(j["values"])} for j in joints]}, path)
assert np.abs(run(path) - angles).max() < 1e-12
model = mujoco.MjModel.from_xml_string(XML.replace('timestep="0.001"', 'timestep="0.0005"'))
assert firmware_controller(model, path).steps_per_tick == 2
for bad in ("0.002", "0.0003"):
    try:
        firmware_controller(mujoco.MjModel.from_xml_string(XML.replace('timestep="0.001"', f'timestep="{bad}"')), path)
    except ValueError as problem:
        assert "1 ms" in str(problem)
    else:
        raise AssertionError(f"a {bad} s timestep was accepted")

# actuatorid-export explains how to simulate a firmware file instead of exporting it
err = io.StringIO()
sys.argv = ["actuatorid-export", "isaaclab", path]
with contextlib.redirect_stderr(err):
    try:
        export.main()
    except SystemExit as stop:
        assert stop.code == 2
message = err.getvalue()
assert "firmware_controller" in message and "sim2servo" in message, message
print(f"firmware model in MuJoCo against simulate_firmware: largest gap {gap:.1e} rad over {len(t)} ticks, two joints")
