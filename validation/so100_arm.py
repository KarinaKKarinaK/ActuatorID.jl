"""Write python/actuatorid/so100.toml from MuJoCo Menagerie's SO-100 (trs_so_arm100, Apache-2.0).

    python validation/so100_arm.py mujoco_menagerie/trs_so_arm100/so_arm100.xml python/actuatorid/so100.toml

The Menagerie model has its zero with the arm stretched out (its ranges are those of the SO-101's
so101_old_calib.xml); LeRobot calibrates both arms to the middle of each range. Each joint's zero
is moved by the offsets that turn so101_old_calib.xml into so101_new_calib.xml (shoulder_lift
-90 deg, elbow_flex +90 deg; found by matching the two models' joint positions over random poses
to 1.3 mm), the joints get LeRobot's names, and the motor and friction values are set to those of
so101.toml, the same STS3215 servo. Then `mujoco_arm.write_arm` writes the links as for the SO-101.
"""

import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from mujoco_arm import write_arm  # noqa: E402

NAMES = {"Rotation": "shoulder_pan", "Pitch": "shoulder_lift", "Elbow": "elbow_flex", "Wrist_Pitch": "wrist_flex",
         "Wrist_Roll": "wrist_roll", "Jaw": "gripper"}
ZERO = [0, -np.pi / 2, np.pi / 2, 0, 0, 0]  # new zero, in the Menagerie model's angles


def main(source, target):
    model = mujoco.MjModel.from_xml_path(source)
    for joint, offset in enumerate(ZERO):  # body turned about its joint axis: model(q) is now the old model(q + offset)
        body, turn, quat = model.jnt_bodyid[joint], np.zeros(4), np.zeros(4)
        mujoco.mju_axisAngle2Quat(turn, model.jnt_axis[joint], offset)
        mujoco.mju_mulQuat(quat, model.body_quat[body], turn)
        model.body_quat[body] = quat
    model.actuator_gainprm[:, 0], model.actuator_biasprm[:, 1], model.actuator_biasprm[:, 2] = 17.8, -17.8, 0
    model.dof_damping[:], model.dof_frictionloss[:], model.dof_armature[:] = 0.6, 0.052, 0.028
    model.actuator_forcerange[:] = [-3.35, 3.35]
    write_arm(model, target)
    text = Path(target).read_text().replace("kv = -0\n", "kv = 0\n")
    for old, new in NAMES.items():
        text = text.replace(f'name = "{old}"', f'name = "{new}"')
    Path(target).write_text(text)


if __name__ == "__main__":
    main(*sys.argv[1:3])
