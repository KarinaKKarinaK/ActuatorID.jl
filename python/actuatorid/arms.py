"""Arm descriptions shipped with the package, by name, for `actuatorid-calibrate --arm NAME`, and any arm from its MuJoCo model.

    so101   SO-101 (TheRobotStudio SO-ARM100 repo, Simulation/SO101/so101_new_calib.xml)
    so100   SO-100 (MuJoCo Menagerie trs_so_arm100, zero moved to the middle of each joint's range)
    lekiwi  the SO-101 arm of LeKiwi: the same links, so the same file
    koch    Koch (MuJoCo Menagerie low_cost_robot_arm)

All except the Koch start from the neutral STS3215 servo of so101_start.toml, under the
SO-101 joint names that LeRobot uses for both arms. `from_mjcf` writes the description and
start of any other arm from its MJCF, and `--arm model.xml` does it on the fly.
"""

import tempfile
import tomllib
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent
ARMS = {"so101": ("so101.toml", "so101_start.toml"), "so100": ("so100.toml", "so101_start.toml"),
        "lekiwi": ("so101.toml", "so101_start.toml"), "koch": ("koch.toml", "koch_start.toml")}


def resolve(arm=None, servos="feetech", names=None):
    """(arm description, starting values) for a preset name, an arm description or an MJCF file (see `from_mjcf`);
    no arm: SO-101, or the Koch for Dynamixel. `names` picks the joints of an MJCF (default: every hinge joint
    an actuator drives)."""
    arm = arm or ("koch" if servos == "dynamixel" else "so101")
    if str(arm) in ARMS:
        links, start = ARMS[str(arm)]
        return HERE / links, HERE / start
    if str(arm).endswith(".xml"):
        folder = Path(tempfile.mkdtemp(prefix="actuatorid_arm_"))
        return from_mjcf(arm, folder / "arm.toml", folder / "start.toml", names)
    return Path(arm), HERE / ARMS["koch" if servos == "dynamixel" else "so101"][1]


def _rotation(quat):
    import mujoco

    matrix = np.zeros(9)
    mujoco.mju_quat2Mat(matrix, quat)
    return matrix.reshape(3, 3)


def links(model, names=None):
    """One link per joint in `names` (default: every hinge joint an actuator drives), in the model's joint order.

    Bodies without one of those joints are merged into the link they ride on, so other joints
    count as locked. Each link has name, parent (index in the list, -1 for the world), position
    and rotation in the parent link's frame, axis, mass, com and inertia (about the com, in the
    link frame). The same as validation/mujoco_arm.py, which wrote the shipped descriptions.
    """
    import mujoco

    if names is None:
        driven = {int(model.actuator_trnid[i, 0]) for i in range(model.nu) if model.actuator_trntype[i] == mujoco.mjtTrn.mjTRN_JOINT}
        chosen = [j for j in range(model.njnt) if j in driven and model.jnt_type[j] == mujoco.mjtJoint.mjJNT_HINGE]
    else:
        chosen = []
        for name in names:
            j = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
            if j < 0:
                raise ValueError(f"the model has no joint {name}")
            chosen.append(j)
        chosen.sort()
    jointed = {}
    for j in chosen:
        body = int(model.jnt_bodyid[j])
        if model.jnt_type[j] != mujoco.mjtJoint.mjJNT_HINGE:
            raise ValueError(f"joint {model.joint(j).name} is not a hinge: only hinge joints can be fitted")
        if model.jnt_pos[j].any():
            raise ValueError(f"joint {model.joint(j).name} sits away from its body's origin (pos), which the arm description cannot hold")
        if body in jointed:
            raise ValueError(f"joints {model.joint(jointed[body]).name} and {model.joint(j).name} share a body")
        jointed[body] = j
    if not jointed:
        raise ValueError("no hinge joint driven by an actuator in the model: name the joints")
    order = {j: k for k, j in enumerate(sorted(jointed.values()))}

    def to_owner(body):
        position, orientation = np.zeros(3), np.eye(3)
        while body != 0 and body not in jointed:
            position = model.body_pos[body] + _rotation(model.body_quat[body]) @ position
            orientation = _rotation(model.body_quat[body]) @ orientation
            body = int(model.body_parentid[body])
        return body, position, orientation

    result = {}
    for body, joint in jointed.items():
        owner, position, orientation = to_owner(int(model.body_parentid[body]))
        result[body] = {"name": model.joint(joint).name, "parent": -1 if owner == 0 else order[jointed[owner]],
                        "position": position + orientation @ model.body_pos[body],
                        "rotation": orientation @ _rotation(model.body_quat[body]), "axis": model.jnt_axis[joint].copy(), "parts": []}
    for body in range(1, model.nbody):
        owner, position, orientation = (body, np.zeros(3), np.eye(3)) if body in jointed else to_owner(body)
        if owner == 0 or model.body_mass[body] == 0:
            continue
        frame = orientation @ _rotation(model.body_iquat[body])
        result[owner]["parts"].append((model.body_mass[body], position + orientation @ model.body_ipos[body],
                                       frame @ np.diag(model.body_inertia[body]) @ frame.T))
    for link in result.values():
        if not link["parts"]:
            raise ValueError(f"the link of joint {link['name']} has no mass")
        mass = sum(part[0] for part in link["parts"])
        com = sum(part[0] * part[1] for part in link["parts"]) / mass
        inertia = np.zeros((3, 3))
        for part_mass, part_com, part_inertia in link.pop("parts"):
            d = part_com - com
            inertia += part_inertia + part_mass * (d @ d * np.eye(3) - np.outer(d, d))
        link.update(mass=mass, com=com, inertia=inertia)
    return [result[body] for body in sorted(result, key=lambda b: jointed[b])]


def _numbers(values):
    return "[" + ", ".join(f"{v:.10g}" for v in np.ravel(values)) + "]"


def from_mjcf(xml, arm_path, start_path=None, names=None):
    """Write the arm description (links, for `fit_arm` and `--arm`) and a neutral start of any arm from its MJCF.

    `names` picks the joints to fit (default: every hinge joint an actuator drives), each
    a hinge on its own body; other joints are held still. The start gives every joint the
    neutral servo of so101_start.toml, by joint position (the last one past six joints), as
    koch_start.toml does for the Koch: a start, not a guess of your servos; the fit moves
    away from it. Returns (arm_path, start_path); `start_path` defaults to arm_path with
    `_start` added.

    Example:

        >>> import os, tempfile, tomllib
        >>> from actuatorid.arms import from_mjcf
        >>> xml = os.path.join(tempfile.mkdtemp(), "two.xml")
        >>> _ = open(xml, "w").write('''<mujoco><worldbody><body name="a"><joint name="j1" axis="0 0 1"/>
        ...   <geom size="0.02 0.1" type="capsule" mass="0.5"/><body pos="0 0 0.2"><joint name="j2" axis="0 1 0"/>
        ...   <geom size="0.02" mass="0.2"/></body></body></worldbody>
        ...   <actuator><position joint="j1"/><position joint="j2"/></actuator></mujoco>''')
        >>> arm, start = from_mjcf(xml, xml.replace(".xml", ".toml"))
        >>> [(j["name"], j["parent"], j["mass"]) for j in tomllib.load(open(arm, "rb"))["joint"]]
        [('j1', 0, 0.5), ('j2', 1, 0.2)]
        >>> [j["name"] for j in tomllib.load(open(start, "rb"))["joint"]]
        ['j1', 'j2']
    """
    import mujoco

    model = mujoco.MjModel.from_xml_path(str(xml))
    found = links(model, names)
    arm_path = Path(arm_path)
    start_path = Path(start_path) if start_path else arm_path.with_name(arm_path.stem + "_start.toml")
    with open(arm_path, "w") as file:
        file.write(f"# Links of {Path(xml).name}, written by actuatorid.arms.from_mjcf\n\ngravity = {_numbers(model.opt.gravity)}\n")
        for link in found:
            file.write(f'\n[[joint]]\nname = "{link["name"]}"\nparent = {link["parent"] + 1}\nposition = {_numbers(link["position"])}\n'
                       f'rotation = {_numbers(link["rotation"])}\naxis = {_numbers(link["axis"])}\nmass = {link["mass"]:.10g}\n'
                       f'com = {_numbers(link["com"])}\ninertia = {_numbers(link["inertia"])}\n')
    with open(HERE / "so101_start.toml", "rb") as file:
        neutral = tomllib.load(file)["joint"]
    with open(start_path, "w") as file:
        file.write(f"# Where a fit of {Path(xml).name} starts: the neutral servo of so101_start.toml in every joint, by position.\n")
        for k, link in enumerate(found):
            servo = neutral[min(k, len(neutral) - 1)]
            file.write(f'\n[[joint]]\nname = "{link["name"]}"\n' + "".join(f"{key} = {value:.10g}\n" for key, value in servo.items() if key != "name"))
    return arm_path, start_path
