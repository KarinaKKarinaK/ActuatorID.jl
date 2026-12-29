"""Plain-Python checks of actuatorid.export (no Julia): run with `python python/test_export.py`."""

import tempfile
from pathlib import Path

import mujoco
import numpy as np

from actuatorid.export import genesis, isaaclab, load_ranges, mjlab, ranges_from, sample, save_ranges, set_values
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

# Genesis: valid Python carrying the fitted numbers, put in with setters the real RigidEntity has,
# copied from Genesis-Embodied-AI/Genesis main, genesis/engine/entities/rigid_entity/rigid_entity.py (2026-12-17)
import importlib.util
source = genesis(dt=0.005, acceleration=SO101_ACCELERATION)
assert compile(source, "genesis", "exec")
names = list(values)
kp_list = ", ".join(f"{values[n]['kp']:.6g}" for n in names)
assert f"KP = [{kp_list}]" in source
assert f"DELAY_STEPS = [{', '.join(str(round(values[n]['delay'] / 0.005)) for n in names)}]" in source
assert "ACCELERATION = [39, 39" in source and "inf" in genesis()  # the shipped values carry no ramp: inf
GENESIS = {"get_joint", "set_dofs_kp", "set_dofs_kv", "set_dofs_force_range", "set_dofs_damping", "set_dofs_frictionloss", "set_dofs_armature"}
class Entity:
    def __init__(self):
        self.calls = {}
    def __getattr__(self, name):
        assert name in GENESIS, name
        if name == "get_joint":
            return lambda joint: types.SimpleNamespace(dofs_idx_local=[10 + names.index(joint)])
        return lambda *args: self.calls.setdefault(name, args)
has_torch = importlib.util.find_spec("torch") is not None
if not has_torch:
    sys.modules["torch"] = types.SimpleNamespace()  # apply() needs no torch, the command filter does
exec(source, space := {})
entity = Entity()
dofs = space["apply"](entity)
assert dofs == [10 + i for i in range(len(names))] and set(entity.calls) == GENESIS - {"get_joint"}
assert np.allclose(entity.calls["set_dofs_kp"][0], [values[n]["kp"] for n in names], rtol=1e-5)
assert np.allclose(entity.calls["set_dofs_force_range"][1], [values[n]["limit"] for n in names], rtol=1e-5)
assert np.allclose(entity.calls["set_dofs_force_range"][0], [-values[n]["limit"] for n in names], rtol=1e-5)
assert np.allclose(entity.calls["set_dofs_frictionloss"][0], [values[n]["friction"] for n in names], rtol=1e-5)
assert all(entity.calls[k][-1] == dofs for k in entity.calls)
# Isaac Lab with a ramp: ACCELERATION and FirmwareRamp come along, and torch only then
assert "torch" not in isaaclab() and compile(ramped := isaaclab(acceleration=SO101_ACCELERATION), "cfg", "exec")
assert '"elbow_flex": 39' in ramped and "class FirmwareRamp" in ramped
if not has_torch:
    del sys.modules["torch"]
    print("torch not installed: the generated FirmwareRamp and Commands were not run")
else:
    import torch
    # the torch ramp in the generated files moves as actuatorid.FirmwareRamp, here batched over two envs
    reference = FirmwareRamp([SO101_ACCELERATION, np.inf], start=[0.0, 0.0], timestep=0.001)
    copied = space["FirmwareRamp"]([SO101_ACCELERATION, float("inf")], torch.zeros(2, 2), 0.001)
    for step in range(500):
        command = [0.2 if step < 300 else -0.1, 0.2]
        assert torch.allclose(copied(torch.tensor([command, command])), torch.tensor(reference(command), dtype=torch.float32).expand(2, 2), atol=1e-5)
    # Commands holds each joint back by its own steps, and without a ramp gives the command as it was then
    commands = space["Commands"](torch.zeros(3), steps=[0, 2, 5], acceleration=[float("inf")] * 3, timestep=0.005)
    out = torch.stack([commands(torch.full((3,), float(k))) for k in range(10)])
    assert torch.equal(out[:, 0], torch.arange(10.0)) and torch.equal(out[:, 1], torch.arange(10.0).sub(2).clamp(min=0))
    assert torch.equal(out[:, 2], torch.arange(10.0).sub(5).clamp(min=0))
    exec(ramped, {})  # the Isaac Lab file runs too, with the stand-in config classes
from actuatorid.calibrate import read_logs

with tempfile.TemporaryDirectory() as folder:
    log = Path(folder) / "log.csv"
    log.write_text("t,command_a,command_b,angle_a,angle_b\n1.0,0.1,0.2,0.0,0.3\n1.5,0.1,0.2,0.05,0.25\n")
    (read,) = read_logs([log], ["a", "b"])
    assert np.array_equal(read["t"], [1.0, 1.5]) and np.allclose(read["angles"][1], [0.05, 0.25])
    try:
        read_logs([log], ["a", "c"])
        raise AssertionError("a missing joint must be an error")
    except ValueError as error:
        assert "command_c" in str(error)
    # calibrate --compare: a wrong entry or a file short of joints stops before Julia starts
    import contextlib  # noqa: E402
    import io  # noqa: E402

    from actuatorid.calibrate import main as calibrate  # noqa: E402

    joints = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
    so101 = Path(folder) / "so101.csv"
    so101.write_text("t," + ",".join(f"command_{j}" for j in joints) + "," + ",".join(f"angle_{j}" for j in joints) + "\n"
                     + "".join(f"{t}," + ",".join(["0.1"] * 12) + "\n" for t in (0.0, 0.5)))
    short = Path(folder) / "short.toml"
    short.write_text('[[joint]]\nname = "shoulder_pan"\nkp = 20\n')
    for wrong, said in (("library:nope", "sts3215-follower"), (str(short), "elbow_flex")):
        stderr = io.StringIO()
        try:
            with contextlib.redirect_stderr(stderr):
                calibrate([str(so101), str(so101), "--compare", wrong, "--out", str(Path(folder) / "x")])
            raise AssertionError("a wrong --compare must stop calibrate")
        except SystemExit:
            assert said in stderr.getvalue() and "juliacall" not in sys.modules
    # --compare model.xml: a model without the arm's joints stops before Julia starts too
    bare = Path(folder) / "bare.xml"
    bare.write_text(XML)
    stderr = io.StringIO()
    try:
        with contextlib.redirect_stderr(stderr):
            calibrate([str(so101), str(so101), "--compare", str(bare), "--out", str(Path(folder) / "x")])
        raise AssertionError("a model without the arm's joints must stop calibrate")
    except SystemExit:
        assert "no joint shoulder_pan" in stderr.getvalue() and "juliacall" not in sys.modules

# sim.replay, for --compare model.xml: the model as it is, its own actuator delay included
from actuatorid.sim import replay  # noqa: E402

t = np.arange(0.0, 0.6, 0.01)
step = np.where(t < 0.2, 0.0, 0.3)[:, None]
plain = replay(mujoco.MjModel.from_xml_string(XML.replace('kp="5"/>', 'kp="5" kv="0.2"/>', 1)), ["elbow_flex"], t, step, [0.0])
late = replay(mujoco.MjModel.from_xml_string(XML.replace('kp="5"/>', 'kp="5" kv="0.2" delay="0.1" nsample="51"/>', 1)), ["elbow_flex"], t, step, [0.0])
moved = np.searchsorted(t, 0.28)
assert plain[0, 0] == 0.0 and abs(plain[-1, 0] - 0.3) < 0.03  # follows the step
assert plain[moved, 0] > 0.05 and abs(late[moved, 0]) < 1e-3 and abs(late[-1, 0] - 0.3) < 0.05  # the delayed one starts 0.1 s later

# the values library: the published fits unchanged, by servo and role or as "library:<entry>"
import tomllib  # noqa: E402

from actuatorid import library  # noqa: E402

assert library.entries() == ["koch-community", "sts3215-community", "sts3215-follower", "sts3215-follower-noramp", "sts3215-leader", "sts3215-leader-noramp"]
for role in ("follower", "leader", "follower-noramp", "leader-noramp"):
    meta = library.metadata("sts3215", role)
    source = Path(__file__).parent.parent / meta["source"]
    with open(source, "rb") as file:
        published = {j["name"]: j for j in tomllib.load(file)["joint"]}
    assert library.get("sts3215", role=role) == published == load_values(f"library:sts3215-{role}"), role
    squares = [j["heldout_mrad"] ** 2 for j in published.values()]
    assert abs(meta["heldout_mrad"] - (sum(squares) / len(squares)) ** 0.5) < 0.01 and meta["role"] == role
# the community entry: medians of public datasets, made by benchmark/community_library.py, no source file here
meta, community = library.metadata("sts3215", "community"), load_values("library:sts3215-community")
assert meta["role"] == "follower" and meta["n_arms"] == len(meta["source"]) == len(set(meta["source"])) >= 10
assert set(meta["licenses"]) <= {"apache-2.0", "mit", "cc0-1.0", "cc-by-4.0"} and meta["heldout_mrad"] > 0
assert list(community) == ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
assert all(0 < j["kp"] < 1000 and 0 <= j["delay"] < 0.2 and j["kp_load"] == 0 for j in community.values())
assert library.get("sts3215", role="community") == community
# the Koch entry: medians of public Koch datasets, made by benchmark/koch_library.py, Koch joint names
meta, koch = library.metadata("koch", "community"), load_values("library:koch-community")
assert meta["n_arms"] == len(meta["source"]) == len(set(meta["source"])) >= 10 and meta["heldout_mrad"] > 0
assert set(meta["licenses"]) <= {"apache-2.0", "mit", "cc0-1.0", "cc-by-4.0"}
assert list(koch) == ["base_rotation", "pitch", "elbow", "wrist_pitch", "wrist_roll", "gripper"]
assert all(0 < j["kp"] < 1000 and 0 <= j["delay"] < 0.2 and j["kp_load"] == 0 for j in koch.values())
assert library.get("koch", role="community") == koch
assert "BuiltinPositionActuatorCfg" in mjlab("library:sts3215-leader") and "DelayedPDActuatorCfg" in isaaclab("library:sts3215-follower")
try:
    library.get("sts3215", role="wrist")
    raise AssertionError("an unknown entry must be an error")
except ValueError as error:
    assert "sts3215-follower" in str(error)

del sys.modules["isaaclab.actuators"], sys.modules["mjlab.actuator"]
print("export: delays, set_values, ranges, the Isaac Lab, mjlab and Genesis exports, the values library check out")
