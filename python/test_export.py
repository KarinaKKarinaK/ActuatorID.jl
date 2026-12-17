"""Plain-Python checks of actuatorid.export (no Julia): run with `python python/test_export.py`."""

import tempfile
from pathlib import Path

import mujoco
import numpy as np

from actuatorid.export import isaaclab, load_ranges, mjlab, ranges_from, sample, save_ranges, set_values
from actuatorid.sim import SO101_VALUES, DelayedCommands, apply_values, load_values, prime, save_values

XML = """<mujoco><worldbody><body><joint name="elbow_flex" axis="0 1 0"/><geom size="0.05" mass="0.2"/>
<body pos="0 0 0.1"><joint name="unfitted" axis="0 1 0"/><geom size="0.05" mass="0.1"/></body></body></worldbody>
<actuator><position joint="elbow_flex" kp="5"/><position joint="unfitted" kp="5"/></actuator></mujoco>"""

# set_values on a compiled model gives the same model as apply_values on the spec
values = load_values()
delay = values["elbow_flex"]["delay"]
spec = mujoco.MjSpec.from_string(XML)
assert apply_values(spec, values) == [0.0, 0.0]  # the delay is in the spec now
assert apply_values(mujoco.MjSpec.from_string(XML), values, native_delay=False) == [delay, 0.0]  # for MJX
expected, model = spec.compile(), mujoco.MjModel.from_xml_string(XML)
assert set_values(model, values) == [delay, 0.0]  # no delay buffer in this one: left to DelayedCommands
for field in ("dof_armature", "dof_damping", "dof_frictionloss", "actuator_gainprm", "actuator_biasprm", "actuator_forcerange", "actuator_forcelimited"):
    assert np.allclose(getattr(model, field), getattr(expected, field)), field
assert np.isclose(expected.actuator_delay[0], delay) and expected.actuator_history[0, 0] > 0
assert set_values(expected, values) == [0.0, 0.0]

# MuJoCo's own delay, primed, moves the arm as DelayedCommands does, to within 0.1 mrad
def run(m, delays):
    data = mujoco.MjData(m)
    data.ctrl[:] = [0.3, 0.0]
    prime(m, data)
    delayed, out = DelayedCommands(delays, m.opt.timestep), []
    for step in range(200):
        data.ctrl[:] = delayed([0.3 if step < 50 else -0.4, 0.1])
        mujoco.mj_step(m, data)
        out.append(data.qpos.copy())
    return np.array(out)
assert np.allclose(run(expected, [0.0, 0.0]), run(model, [delay, 0.0]), atol=1e-4)
short = mujoco.MjModel.from_xml_string(XML.replace('kp="5"/>', f'kp="5" delay="{delay}" nsample="2"/>', 1))
try:
    prime(short, mujoco.MjData(short))
    raise AssertionError("a buffer too short for its delay should raise")
except ValueError:
    pass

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
# every generated config uses only fields the real classes have, copied from the sources:
# isaac-sim/IsaacLab main, source/isaaclab/isaaclab/actuators/actuator_{base_cfg,pd_cfg,bam_cfg}.py,
# and mujocolab/mjlab main, src/mjlab/actuator/{actuator,builtin_actuator}.py (2026-12-12)
import sys, types
BASE = {"class_type", "joint_names_expr", "actuator_effort_limit", "actuator_velocity_limit", "joint_effort_limit",
        "joint_velocity_limit", "stiffness", "damping", "armature", "friction", "dynamic_friction", "viscous_friction"}
FIELDS = {
    "DelayedPDActuatorCfg": BASE | {"min_delay", "max_delay"},
    "DelayedImplicitActuatorCfg": BASE | {"min_delay", "max_delay"},
    "BamActuatorCfg": BASE | {"motor", "kp_fw", "vin", "vin_range", "vin_drop_gain_range", "vin_min", "min_delay", "max_delay",
                              "delay_hold_prob", "delay_update_period", "backlash_joint_template", "stiff_frictionloss"},
    "BamMotorCfg": {"model", "kt", "resistance", "error_gain", "max_pwm", "max_current", "friction_base", "friction_viscous",
                    "friction_stribeck", "dtheta_stribeck", "alpha", "load_friction_motor", "load_friction_external",
                    "load_friction_motor_stribeck", "load_friction_external_stribeck", "load_friction_motor_quad",
                    "load_friction_external_quad"},
    "BuiltinPositionActuatorCfg": {"target_names_expr", "transmission_type", "armature", "frictionloss", "viscous_damping",
                                   "delay_min_lag", "delay_max_lag", "delay_hold_prob", "delay_update_period",
                                   "delay_per_env_phase", "stiffness", "damping", "effort_limit"},
}
def stand_in(name):
    def build(**kwargs):
        unknown = set(kwargs) - FIELDS[name]
        assert not unknown, (name, unknown)
        return types.SimpleNamespace(**kwargs)
    return build
for module in ("isaaclab.actuators", "mjlab.actuator"):
    sys.modules[module] = types.SimpleNamespace(**{n: stand_in(n) for n in FIELDS})
built = {}
for kind in ("delayed_pd", "delayed_implicit", "bam"):
    exec(isaaclab(dt=0.005, kind=kind), space := {})
    built[kind] = space["ACTUATORS"]
    assert built[kind].keys() == values.keys(), kind
exec(mjlab(dt=0.005), space := {})
assert len(space["ACTUATORS"]) == len(values) and space["ACTUATORS"][2].delay_min_lag == round(values[space["ACTUATORS"][2].target_names_expr[0]]["delay"] / 0.005)
# an implicit actuator is clipped by the solver: the limit has to be joint_effort_limit
assert built["delayed_implicit"]["elbow_flex"].joint_effort_limit == float(f"{values['elbow_flex']['limit']:.6g}")
# the BAM motor gives the fitted actuator's torque: kp * error - kv * v, up to the stall torque
for name, cfg in built["bam"].items():
    m, joint = cfg.motor, values[name]
    for share_e, share_v in [(0.3, 0.0), (0.4, 0.2), (-0.5, -0.3)]:  # shares of the stall torque, below saturation
        error, v = share_e * joint["limit"] / joint["kp"], share_v * joint["limit"] / joint["kv"]
        duty = max(-1.0, min(1.0, cfg.kp_fw * m.error_gain * error))
        torque = m.kt * (duty * cfg.vin - m.kt * v) / m.resistance
        assert abs(duty) < 1 and np.isclose(torque, joint["kp"] * error - joint["kv"] * v, rtol=1e-4), (name, error, v)
    assert np.isclose(cfg.vin * m.kt / m.resistance, joint["limit"], rtol=1e-4)  # stall torque at full duty
del sys.modules["isaaclab.actuators"], sys.modules["mjlab.actuator"]
# presets load by name
from actuatorid.sim import presets
assert "so101_rebeldot" in presets() and load_values("so101_rebeldot")["shoulder_lift"]["kp"] > 0

# the firmware ramp: a step turns into a move that never accelerates faster than allowed, and settles
from actuatorid import SO101_ACCELERATION, FirmwareRamp
assert abs(SO101_ACCELERATION - 39.0) < 0.05
ramp = FirmwareRamp(SO101_ACCELERATION, start=[0.0, 0.0], timestep=0.001)
goals = np.array([ramp([0.2, 0.0]) for _ in range(500)])
assert abs(goals[-1, 0] - 0.2) < 1e-9 and np.all(goals[:, 1] == 0)
assert np.max(np.abs(np.diff(goals[:, 0], 2))) / 0.001**2 <= SO101_ACCELERATION * 1.0001
# one limit per joint: the first ramps as before, the second has none and takes its command as it is
ramp = FirmwareRamp([SO101_ACCELERATION, np.inf], start=[0.0, 0.0], timestep=0.001)
both = np.array([ramp([0.2, 0.2]) for _ in range(500)])
assert np.array_equal(both[:, 0], goals[:, 0]) and np.all(both[:, 1] == 0.2)
from actuatorid.calibrate import read_logs

with tempfile.TemporaryDirectory() as folder:
    log = Path(folder) / "log.csv"
    log.write_text("t,command_a,command_b,angle_a,angle_b\n1.0,0.1,0.2,0.0,0.3\n1.5,0.1,0.2,0.05,0.25\n")
    (read,) = read_logs([log], ["a", "b"])
    assert np.allclose(read["t"], [0.0, 0.5]) and np.allclose(read["angles"][1], [0.05, 0.25])
    try:
        read_logs([log], ["a", "c"])
        raise AssertionError("a missing joint must be an error")
    except ValueError as error:
        assert "command_c" in str(error)

# the values library: the published fits unchanged, by servo and role or as "library:<entry>"
import tomllib  # noqa: E402

from actuatorid import library  # noqa: E402

assert library.entries() == ["sts3215-follower", "sts3215-leader"]
for role in ("follower", "leader"):
    meta = library.metadata("sts3215", role)
    source = Path(__file__).parent.parent / meta["source"]
    with open(source, "rb") as file:
        published = {j["name"]: j for j in tomllib.load(file)["joint"]}
    assert library.get("sts3215", role=role) == published == load_values(f"library:sts3215-{role}"), role
    squares = [j["heldout_mrad"] ** 2 for j in published.values()]
    assert abs(meta["heldout_mrad"] - (sum(squares) / len(squares)) ** 0.5) < 0.01 and meta["role"] == role
assert "BuiltinPositionActuatorCfg" in mjlab("library:sts3215-leader") and "DelayedPDActuatorCfg" in isaaclab("library:sts3215-follower")
try:
    library.get("sts3215", role="wrist")
    raise AssertionError("an unknown entry must be an error")
except ValueError as error:
    assert "sts3215-follower" in str(error)

print("export: delays, set_values, ranges, the Isaac Lab and mjlab configs, the values library check out")
