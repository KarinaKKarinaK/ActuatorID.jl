"""LeRobot's two calibration conventions for SO-100 and SO-101 arms, and the map from the old one to the model's.

LeRobot 0.2 and later (and SO-ARM100's so101_new_calib.xml) put each joint's zero in the middle of its range.
LeRobot before 0.2 (datasets with `main_shoulder_pan` joint names, before mid-2025) put it at the "zero
position": the arm stretched out horizontally, gripper closed. Its sign: the "rotated position" reads +90 deg
on every joint (upper arm up, forearm forward, gripper pointing down), see run_arm_manual_calibration and
apply_calibration in
https://github.com/huggingface/lerobot/blob/42bf1e8b9df3d38b3898b24e46b5e0386910c466/lerobot/common/robot_devices/robots/feetech_calibration.py
https://github.com/huggingface/lerobot/blob/42bf1e8b9df3d38b3898b24e46b5e0386910c466/lerobot/common/robot_devices/motors/feetech.py
and the photos media/so100/follower_zero.webp and follower_rotated.webp at that commit.

OLD below maps an old-convention angle to the model's: model = sign * old + offset, in degrees. Derived from
SO-ARM100's so101_old_calib.xml (zero: arm stretched out horizontally) against so101_new_calib.xml, both at
https://github.com/TheRobotStudio/SO-ARM100/tree/main/Simulation/SO101 : matching the joint positions of the
two models (under 0.3 mm apart) gives new = old_xml + (0, +90, -90, 0, +2.8, 0) deg, same axes. The old xml
turns shoulder_lift the other way from LeRobot's +90 rotated position (its +90 points the upper arm down, out of
its -190 to 10 deg range), hence the -1 there. shoulder_pan and wrist_roll signs follow so101_old_calib.xml, as
the photos do not settle them; gravity does not act on either, so a wrong sign there would barely change a fit.
The gripper is left as it is: old LeRobot stored it 0 to 100 between the zero and rotated positions, which the
degrees reader already takes as 0 to 100 deg. SO-100 and SO-101 share the joint layout and the calibration code.

The Koch (Dynamixel) has the same two conventions in LeRobot. KOCH_OLD maps LeRobot before 0.2's Koch angles to MuJoCo
Menagerie's low_cost_robot_arm.xml (the model of koch.toml), from run_arm_calibration in
https://github.com/huggingface/lerobot/blob/42bf1e8b9df3d38b3898b24e46b5e0386910c466/lerobot/common/robot_devices/robots/dynamixel_calibration.py
and the photos media/koch/follower_zero.webp and follower_rotated.webp at that commit: zero is the arm stretched out
horizontally, gripper closed; +90 on every joint is the upper arm up, forearm forward, gripper pointing down, and every
joint, the gripper too, is stored in degrees. The Menagerie model's zero is the upper arm up, forearm and gripper
forward, and its pitch turns the upper arm back, its elbow the forearm down, its wrist_pitch the gripper up and its
gripper closed at 0, open below. So pitch = lift - 90, elbow = elbow - 90, wrist_pitch = -wrist, gripper = -gripper.
base_rotation and wrist_roll are left as stored (the photos do not settle them; gravity barely acts on them). LeRobot
0.2's Koch zero (the middle of each recorded range) has no known place in that model, so only the old one is mapped.
"""

import re

import numpy as np

from . import ui

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
OLD = {"shoulder_pan": (1, 0.0), "shoulder_lift": (-1, 90.0), "elbow_flex": (1, -90.0),
       "wrist_flex": (1, 0.0), "wrist_roll": (1, 2.8), "gripper": (1, 0.0)}
# so101_new_calib.xml's joint ranges, deg; the gripper is left out of the check (its scale differs between datasets)
RANGES = {"shoulder_pan": (-110.0, 110.0), "shoulder_lift": (-100.0, 100.0), "elbow_flex": (-96.83, 96.83),
          "wrist_flex": (-95.0, 95.0), "wrist_roll": (-157.2, 162.8)}
KOCH = ["base_rotation", "pitch", "elbow", "wrist_pitch", "wrist_roll", "gripper"]  # koch.toml, Menagerie's joint names
KOCH_OLD = {"base_rotation": (1, 0.0), "pitch": (1, -90.0), "elbow": (1, -90.0), "wrist_pitch": (-1, 0.0),
            "wrist_roll": (1, 0.0), "gripper": (-1, 0.0)}
# low_cost_robot_arm.xml's joint ranges, deg (rad there); the gripper left out as above
KOCH_RANGES = {"base_rotation": (-126.05, 126.05), "pitch": (-89.95, 34.38), "elbow": (-89.95, 83.08),
               "wrist_pitch": (-114.59, 114.59), "wrist_roll": (-179.91, 179.91)}
MARGIN, SHARE = 0.05, 0.05  # rad past a range, share of samples: actuatorid-calibrate --compare's rule
CHOICES = ["auto", "old", "new"]


def names_say(info):
    """"old" if meta/info.json has LeRobot before 0.2's `main_` joint names, "new" for 0.2's `.pos` names, else None."""
    names = (info or {}).get("features", {}).get("action", {}).get("names")
    if isinstance(names, dict):
        names = next(iter(names.values()), None)
    first = str((names or [""])[0])
    return "old" if first.startswith("main_") else "new" if re.search(r"\.pos$", first) else None


def tables(names):
    """(map from the old convention, model ranges) for the arm whose joints are `names`: the Koch or the SO-101."""
    return (KOCH_OLD, KOCH_RANGES) if "base_rotation" in names else (OLD, RANGES)


def to_model(logs, names):
    """`logs` (t, commands, angles in rad, joints in `names` order) with every joint moved from the old convention."""
    old = tables(names)[0]
    sign = np.array([old[n][0] if n in old else 1 for n in names], dtype=float)
    offset = np.radians([old[n][1] if n in old else 0.0 for n in names])
    return [{**log, "commands": np.asarray(log["commands"]) * sign + offset, "angles": np.asarray(log["angles"]) * sign + offset}
            for log in logs]


def outside(logs, names):
    """Joints of `logs` (rad) with over SHARE of the follower's samples more than MARGIN past the model's range."""
    angles = np.vstack([np.asarray(log["angles"]) for log in logs])
    ranges = tables(names)[1]
    out = []
    for i, n in enumerate(names):
        if n in ranges:
            low, high = np.radians(ranges[n])
            if ((angles[:, i] < low - MARGIN) | (angles[:, i] > high + MARGIN)).mean() > SHARE:
                out.append(n)
    return out


def detect(info, logs, names, units="degrees"):
    """("old", "new" or None, reason) for degrees `logs` (rad) of an SO-100/SO-101 or a Koch. "old" needs both the joint
    names of LeRobot before 0.2 and the data: past the model's ranges as stored, inside them once mapped. None: not clear."""
    if units != "degrees" or not set(tables(names)[1]) <= set(names):
        return None, "not an SO-101 or Koch joint set in degrees: the old convention only applies to degrees data of these joints"
    said = names_say(info)
    plain, mapped = outside(logs, names), outside(to_model(logs, names), names)
    past = f"past them as stored: {', '.join(plain)}" if plain else ""
    if not plain and (mapped or said != "old"):
        return "new", "angles inside the model's ranges as stored"
    if plain and not mapped and said == "old":
        return "old", f"main_ joint names, and the angles fit the model's ranges only once shifted to its zeros ({past})"
    if plain and not mapped:
        return None, f"the angles fit the model's ranges only once shifted to its zeros, but the joint names are LeRobot 0.2+ ones ({past})"
    if not plain:
        return None, "the angles fit the model's ranges both as stored and shifted to its zeros"
    return None, f"the angles leave the model's ranges both as stored and shifted ({past}; shifted: {', '.join(mapped)})"


def describe(found, why):
    """One plain line on a dataset's calibration convention, from detect's (found, why).

    Example:

        >>> describe("new", "angles inside the model's ranges as stored")
        "new (LeRobot 0.2+), angles inside the model's ranges as stored"
    """
    name = {"new": "new (LeRobot 0.2+)", "old": "old (LeRobot before 0.2)"}.get(found, "unclear")
    return f"{name}, {why}" if found else f"{name}: {why}"


def apply(info, logs, names, calibration="auto", units="degrees", label="dataset"):
    """(logs in the model's convention, "old" or "new"): `calibration` old maps, new leaves them, auto maps only when
    detect says "old". Prints what it did unless nothing was asked (new)."""
    if calibration not in CHOICES:
        raise ValueError(f"calibration {calibration!r} is not one of {CHOICES}")
    if calibration == "new":
        return logs, "new"
    found, why = detect(info, logs, names, units)
    if calibration == "old":
        if units != "degrees":
            raise ValueError(f"{label}: --calibration old needs degrees data (LeRobot before 0.2 stored degrees)")
        ui.info(ui.labelled("calibration", f"old, as asked: shifted to the model's zeros (the data says {describe(found, why)})"))
        return to_model(logs, names), "old"
    if found == "old":
        ui.info(ui.labelled("calibration", f"{describe(found, why)}; shifted to the model's zeros (--calibration new keeps them as stored)"))
        return to_model(logs, names), "old"
    ui.info(ui.labelled("calibration", describe(found, why) + ("" if found == "new" else "; kept as stored (--calibration old shifts them)")))
    return logs, "new"
