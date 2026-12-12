"""Plain-Python checks of actuatorid.export (no Julia): run with `python python/test_export.py`."""

import tempfile
from pathlib import Path

import mujoco
import numpy as np

from actuatorid.export import isaaclab, load_ranges, ranges_from, sample, save_ranges, set_values
from actuatorid.sim import SO101_VALUES, apply_values, load_values, save_values

XML = """<mujoco><worldbody><body><joint name="elbow_flex" axis="0 1 0"/><geom size="0.05" mass="0.2"/>
<body pos="0 0 0.1"><joint name="unfitted" axis="0 1 0"/><geom size="0.05" mass="0.1"/></body></body></worldbody>
<actuator><position joint="elbow_flex" kp="5"/><position joint="unfitted" kp="5"/></actuator></mujoco>"""

# set_values on a compiled model gives the same model as apply_values on the spec
values = load_values()
spec = mujoco.MjSpec.from_string(XML)
expected_delays = apply_values(spec, values)
expected, model = spec.compile(), mujoco.MjModel.from_xml_string(XML)
assert set_values(model, values) == expected_delays
for field in ("dof_armature", "dof_damping", "dof_frictionloss", "actuator_gainprm", "actuator_biasprm", "actuator_forcerange", "actuator_forcelimited"):
    assert np.allclose(getattr(model, field), getattr(expected, field)), field

# ranges: two fits span every value, a draw stays inside, the file round-trips
with tempfile.TemporaryDirectory() as folder:
    shifted = Path(folder, "shifted.toml")
    save_values([{"name": n, "values": {k: 2 * v if k == "kp" else v for k, v in j.items() if k != "name"}} for n, j in values.items()], shifted)
    ranges = ranges_from([SO101_VALUES, shifted], margin=0.1)
    kp = values["elbow_flex"]["kp"]
    assert np.allclose(ranges["elbow_flex"]["kp"], (kp - 0.15 * kp, 2 * kp + 0.15 * kp))
    save_ranges(ranges, Path(folder, "r.toml"))
    assert load_ranges(Path(folder, "r.toml")).keys() == ranges.keys()
draw = sample(load_ranges(), np.random.default_rng(0))
for name, joint in load_ranges().items():
    for key, (low, high) in joint.items():
        assert low <= draw[name][key] <= high, (name, key)

# Isaac Lab source is valid Python with one config per joint and delays in steps
source = isaaclab(dt=0.005)
assert compile(source, "cfg", "exec") and source.count("DelayedPDActuatorCfg(") == len(values)
assert f"min_delay={round(values['elbow_flex']['delay'] / 0.005)}," in source
# presets load by name
from actuatorid.sim import presets
assert "so101_rebeldot" in presets() and load_values("so101_rebeldot")["shoulder_lift"]["kp"] > 0

print("export: set_values, ranges and the Isaac Lab configs check out")
