"""The Genesis export inside Genesis (pip install genesis-world), skipped without it: run with `python python/test_genesis.py`."""

import importlib.util
import sys
import tempfile
from pathlib import Path

if importlib.util.find_spec("genesis") is None:
    print("genesis not installed: skipped")
    sys.exit(0)

import genesis as gs
import numpy as np
import torch

from actuatorid.export import genesis
from actuatorid.sim import SO101_ACCELERATION, load_values

# a chain with the SO-101's six joint names, enough to carry the values
values = load_values()
body = ""
for name in reversed(list(values)):
    body = f'<body pos="0 0 0.05"><joint name="{name}" axis="0 1 0" range="-3 3"/><geom size="0.02" mass="0.1"/>{body}</body>'
xml = f"<mujoco><compiler angle=\"radian\"/><worldbody>{body}</worldbody></mujoco>"

dt = 0.005
space = {}
exec(genesis(dt=dt, acceleration=SO101_ACCELERATION), space)
gs.init(backend=gs.cpu, logging_level="warning")
scene = gs.Scene(sim_options=gs.options.SimOptions(dt=dt, gravity=(0, 0, 0)), show_viewer=False)
with tempfile.TemporaryDirectory() as folder:
    path = Path(folder, "chain.xml")
    path.write_text(xml)
    arm = scene.add_entity(gs.morphs.MJCF(file=str(path)))
    scene.build()
dofs = space["apply"](arm)
assert np.allclose(arm.get_dofs_kp(dofs).cpu(), [values[n]["kp"] for n in values], rtol=1e-5)
assert np.allclose(arm.get_dofs_force_range(dofs)[1].cpu(), [values[n]["limit"] for n in values], rtol=1e-5)
assert np.allclose(arm.get_dofs_armature(dofs).cpu(), [values[n]["armature"] for n in values], rtol=1e-5)

# a step command: nothing moves before the delay, then each joint heads for the target
commands = space["Commands"](start=arm.get_dofs_position(dofs))
target = torch.full((len(dofs),), 0.3)
first = []
for step in range(200):
    arm.control_dofs_position(commands(target), dofs)
    scene.step()
    first.append(arm.get_dofs_position(dofs).cpu().numpy().copy())
first = np.array(first)
assert np.all(np.abs(first[0]) < 1e-3) and np.allclose(first[-1], 0.3, atol=0.02), first[-1]
print("genesis: the exported values load into Genesis", gs.__version__, "and the arm follows a delayed, ramped step")
