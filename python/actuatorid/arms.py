"""Arm descriptions shipped with the package, by name, for `actuatorid-calibrate --arm NAME`.

    so101   SO-101 (TheRobotStudio SO-ARM100 repo, Simulation/SO101/so101_new_calib.xml)
    so100   SO-100 (MuJoCo Menagerie trs_so_arm100, zero moved to the middle of each joint's range)
    lekiwi  the SO-101 arm of LeKiwi: the same links, so the same file
    koch    Koch (MuJoCo Menagerie low_cost_robot_arm)

All except the Koch start from the neutral STS3215 servo of so101_start.toml, under the
SO-101 joint names that LeRobot uses for both arms.
"""

from pathlib import Path

HERE = Path(__file__).parent
ARMS = {"so101": ("so101.toml", "so101_start.toml"), "so100": ("so100.toml", "so101_start.toml"),
        "lekiwi": ("so101.toml", "so101_start.toml"), "koch": ("koch.toml", "koch_start.toml")}


def resolve(arm=None, servos="feetech"):
    """(arm description, starting values) for a preset name or a path; no arm: SO-101, or the Koch for Dynamixel."""
    arm = arm or ("koch" if servos == "dynamixel" else "so101")
    if str(arm) in ARMS:
        links, start = ARMS[str(arm)]
        return HERE / links, HERE / start
    return Path(arm), HERE / ARMS["koch" if servos == "dynamixel" else "so101"][1]
