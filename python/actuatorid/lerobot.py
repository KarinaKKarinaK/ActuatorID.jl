"""From episodes of a LeRobot dataset to actuator values for a MuJoCo model, in one command.

    pip install "actuatorid[lerobot]"
    actuatorid-lerobot file-000.parquet --units normalized --range-deg 200 --out so101_actuators

A LeRobot episode stores what the arm was told (`action`) and where it was
(`observation.state`). All episodes but the last are fitted, the last one is predicted,
and the error on it is printed next to that of a simulator without an actuator model.
Writes `<out>.xml`, the joint and actuator lines to paste into the MuJoCo model, and
`<out>.toml` with the same values. With `--model so101_new_calib.xml` it also writes a
calibrated copy of that model file, ready to load.

With `--check values.toml` nothing is fitted: every chosen episode is replayed with
saved values and each joint's error is set against the error it had when the values
were fitted. A joint that is now much worse has a worn servo, a loose horn or a changed
calibration. Run it on each new recording session to catch that early.

The arm is an SO-100 or SO-101 unless `--arm` names another description (as
`validation/mujoco_arm.py` of ActuatorID.jl writes it) and `--start` its starting values.

Units: LeRobot stores degrees when the robot was configured with `use_degrees` (the
gripper even then as 0 to 100 over its range, the last value of `--range-deg`),
otherwise -100 to 100 over each joint's calibrated range (`--units normalized
--range-deg`, one value or one per joint). Zero is taken as the model's zero angle.
At 30 frames per second the lag and the delay are measured well, the rest roughly, and
a gripper that closes on objects is not something an actuator model predicts.

LeRobot's calibration of an arm (`lerobot-calibrate --robot.type=so101_follower
--robot.id=my_arm`) is read with `calibration_file` and `read_calibration`, no LeRobot
install needed; `actuatorid-calibrate --lerobot-id my_arm` uses it for the servo ids, a check
of each servo's stored limits and, for LeRobot files, `--range-deg`.
"""

import json
import math
import os
import tomllib
from pathlib import Path

import numpy as np

from . import ui

HERE = Path(__file__).parent

# --robot.type / --teleop.type: (folder, the class's `name`, the folder of LeRobot 0.4 and older)
LEROBOT_TYPES = {
    "so100_follower": ("robots", "so_follower", "so100_follower"),
    "so101_follower": ("robots", "so_follower", "so101_follower"),
    "so100_leader": ("teleoperators", "so_leader", "so100_leader"),
    "so101_leader": ("teleoperators", "so_leader", "so101_leader"),
}
CALIBRATION_KEYS = ("id", "drive_mode", "homing_offset", "range_min", "range_max")


def calibration_dir():
    """LeRobot's calibration folder: $HF_LEROBOT_CALIBRATION, else $HF_LEROBOT_HOME/calibration,
    else $HF_HOME/lerobot/calibration, by default ~/.cache/huggingface/lerobot/calibration.

    Example:

        from actuatorid.lerobot import calibration_dir

        calibration_dir()                     # Path('~/.cache/huggingface/lerobot/calibration'), expanded
    """
    if os.getenv("HF_LEROBOT_CALIBRATION"):
        return Path(os.environ["HF_LEROBOT_CALIBRATION"]).expanduser()
    hf_home = os.getenv("HF_HOME") or os.path.join(os.getenv("XDG_CACHE_HOME", "~/.cache"), "huggingface")
    return Path(os.getenv("HF_LEROBOT_HOME") or os.path.join(hf_home, "lerobot")).expanduser() / "calibration"


def calibration_file(robot_type, robot_id, folder=None):
    """The JSON LeRobot wrote for `--robot.type=robot_type --robot.id=robot_id`. `folder` is
    LeRobot's `--robot.calibration_dir` when that was given, else the default folder is searched.

    Example:

        from actuatorid.lerobot import calibration_file

        calibration_file("so101_follower", "my_arm")
        # <calibration_dir()>/robots/so_follower/my_arm.json, or robots/so101_follower/my_arm.json
    """
    if robot_type not in LEROBOT_TYPES:
        raise ValueError(f"unknown LeRobot type {robot_type!r}; known: {', '.join(LEROBOT_TYPES)}")
    kind, name, old = LEROBOT_TYPES[robot_type]
    tried = [Path(folder) / f"{robot_id}.json"] if folder else [calibration_dir() / kind / d / f"{robot_id}.json" for d in (name, old)]
    for path in tried:
        if path.is_file():
            return path
    raise FileNotFoundError(f"no LeRobot calibration for id {robot_id!r}: looked for {' and '.join(map(str, tried))}; "
                            f"run lerobot-calibrate with --{'teleop' if kind == 'teleoperators' else 'robot'}.id={robot_id} first")


def read_calibration(path, names):
    """{joint: {id, drive_mode, homing_offset, range_min, range_max}} from a LeRobot calibration
    JSON, for the joints `names`, in that order. Raw counts, as LeRobot writes them to the servos.

    Example:

        from actuatorid.lerobot import calibration_file, read_calibration

        calibration = read_calibration(calibration_file("so101_follower", "my_arm"), ["shoulder_pan"])
        # {'shoulder_pan': {'id': 1, 'drive_mode': 0, 'homing_offset': 0, 'range_min': 1000, 'range_max': 3048}}
    """
    with open(path) as file:
        table = json.load(file)
    missing = [n for n in names if n not in table]
    if missing:
        raise ValueError(f"{path}: no joint {', '.join(missing)}; it has {', '.join(table)}")
    calibration = {}
    for name in names:
        motor = table[name]
        if not all(isinstance(motor.get(k), int) for k in CALIBRATION_KEYS):
            raise ValueError(f"{path}: {name} needs integer {', '.join(CALIBRATION_KEYS)}")
        if not motor["range_min"] < motor["range_max"]:
            raise ValueError(f"{path}: {name} has range_min {motor['range_min']} not below range_max {motor['range_max']}")
        if motor["drive_mode"]:  # LeRobot flips such a joint in software, the recorder does not
            raise ValueError(f"{path}: {name} is inverted (drive_mode 1), which is not supported yet")
        calibration[name] = {k: motor[k] for k in CALIBRATION_KEYS}
    if len({m["id"] for m in calibration.values()}) < len(names):
        raise ValueError(f"{path}: two joints share a servo id")
    return calibration


def range_degrees(calibration):
    """Calibrated range of each joint in degrees, for `--range-deg` with LeRobot files.

    Example:

        >>> from actuatorid.lerobot import range_degrees
        >>> range_degrees({"shoulder_pan": {"range_min": 1000, "range_max": 3048}})
        [180.0]
    """
    return [(m["range_max"] - m["range_min"]) * 360 / 4096 for m in calibration.values()]


def episodes(parquet, units="degrees", range_deg=None, chosen=None):
    """Logs for `fit_arm` from one parquet file: a dict with t, commands and angles in radians per episode.

    Example:

        from actuatorid.lerobot import episodes

        logs = episodes("file-000.parquet", units="normalized", range_deg=[200])
        len(logs)                             # one log per episode in the file
        logs[0]["commands"].shape             # (frames, joints), rad
    """
    import pandas as pd

    frames = pd.read_parquet(parquet)
    index = frames["episode_index"] if "episode_index" in frames else pd.Series(0, index=frames.index)
    logs = []
    for episode in sorted(index.unique()) if chosen is None else chosen:
        part = frames[index == episode].sort_values("timestamp")
        if part.empty:
            raise ValueError(f"no frames for episode {episode}")
        commands = np.stack(part["action"].to_numpy()).astype(float)
        angles = np.stack(part["observation.state"].to_numpy()).astype(float)
        joints = commands.shape[1]
        if units == "degrees":
            # the gripper, the last joint, stays 0 to 100 over its range even with use_degrees
            scale = np.full(joints, math.pi / 180)
            scale[-1] = math.radians(list(range_deg)[-1] if range_deg else 100.0) / 100  # without a range: 100 degrees, as before
        else:
            ranges = list(range_deg) * joints if len(range_deg) == 1 else list(range_deg)
            if len(ranges) != joints:
                raise ValueError("range_deg needs one value or one per joint")
            # -100 to 100 spans the range of a joint; the last joint, the gripper, is stored as 0 to 100
            scale = np.array([math.radians(r) / (100 if i == joints - 1 else 200) for i, r in enumerate(ranges)])
        time = part["timestamp"].to_numpy(dtype=float)
        logs.append({"t": time - time[0], "commands": commands * scale, "angles": angles * scale})
    return logs


def check(arm, values_file, logs, tolerance):
    """Replay `logs` with saved values; print each joint's error against the one at fit time.

    Example:

        from actuatorid.lerobot import check, episodes

        status = check("arm.toml", "my_arm.toml", episodes("file-001.parquet"), 1.5)
        # prints a table per joint, status warn where now > 1.5 times the error at fit time
        status                                # 0 if no joint got worse, else 1
    """
    import actuatorid

    ui.start_julia()
    from actuatorid.core import _SERVO

    from .sim import load_values

    table = load_values(values_file)
    joints = [{k: joint[k] for k in _SERVO if k in joint} for joint in table.values()]
    squares = np.zeros(len(joints))
    samples = 0
    for log in logs:
        model = actuatorid.simulate_arm(arm, joints, log["t"], log["commands"], log["angles"][0])
        squares += np.sum((model - log["angles"]) ** 2, axis=0)
        samples += len(log["t"])
    worse = []
    rows = []
    for (name, joint), square in zip(table.items(), squares):
        now, before = 1000 * float(np.sqrt(square / samples)), joint.get("heldout_mrad")
        # a 1 mrad floor, so a joint fitted to near zero is not flagged for noise
        flag = before is not None and now > tolerance * max(before, 1.0)
        worse += [name] if flag else []
        rows.append([name, "" if before is None else f"{before:.1f}", f"{now:.1f}", ui.mark("warn" if flag else "ok")])
    print(ui.section(f"Replayed {len(logs)} episode(s) with {values_file}") + "\n"
          + ui.table(["joint", "at fit time", "now", "status"], rows, units=["", "mrad", "mrad", ""]))
    print("\n" + (f"worse than {tolerance:g} times the fit: {', '.join(worse)}; refit or check those servos" if worse else "no joint got worse"))
    return 1 if worse else 0


@ui.command
def main():
    """Command line entry point of `actuatorid-lerobot`: fit an arm to a LeRobot dataset. Run with `--help` for every option.

    Example:

        actuatorid-lerobot file-000.parquet --units normalized --range-deg 200 --out my_arm --model so101_new_calib.xml
    """
    parser = ui.ArgumentParser(description=__doc__.split("\n")[0], quiet=True, julia=True,
                               epilog="examples:\n"
                                      "  actuatorid lerobot file-000.parquet --units normalized --range-deg 200 --out so101_actuators\n"
                                      "  actuatorid lerobot file-000.parquet --units degrees --out my_arm --model so101_new_calib.xml\n"
                                      "  actuatorid lerobot file-001.parquet --check my_arm.toml   # has a joint got worse?")
    parser.add_argument("parquet", help="episode or chunk file of the dataset")
    parser.add_argument("--out", required=True, help="path of the .xml and .toml to write, without the ending")
    parser.add_argument("--episodes", type=int, nargs="+", default=None, help="episodes to use (default: all in the file); the last one is the test")
    parser.add_argument("--units", choices=["degrees", "normalized"], default="degrees")
    parser.add_argument("--range-deg", type=float, nargs="+", default=None, help="calibrated range of the joints, for normalized data")
    parser.add_argument("--arm", default=HERE / "so101.toml", help="description of the links (default: SO-101)")
    parser.add_argument("--acceleration", default=None, help="the servos' acceleration limit, rad/s^2, or 'fit' to try none, 20, 40 and 80 and keep the best on the fitted episodes; simulate with actuatorid.FirmwareRamp then")
    parser.add_argument("--start", default=HERE / "so101_start.toml", help="starting values (default: a neutral servo in every SO-101 joint)")
    parser.add_argument("--check", default=None, help="values file written by an earlier fit: replay with it, fit nothing, flag joints that got worse")
    parser.add_argument("--tolerance", type=float, default=1.5, help="with --check, flag a joint whose error grew by more than this factor")
    parser.add_argument("--model", default=None, help="MuJoCo model file of the arm: also write a calibrated copy of it, in its folder so the meshes are found")
    args = parser.parse_args()
    if args.units == "normalized" and args.range_deg is None:
        parser.error("--units normalized needs --range-deg")

    ui.header("actuatorid lerobot")
    import actuatorid  # Julia starts on the first fit, only after the arguments are checked

    try:
        logs = episodes(args.parquet, args.units, args.range_deg, args.episodes)
    except (OSError, ValueError) as problem:
        ui.fail(*ui.problem(problem))
    if args.check:
        return check(args.arm, args.check, logs, args.tolerance)
    if len(logs) < 2:
        parser.error("need at least two episodes: one to fit, one to test")
    with open(args.start, "rb") as file:
        start = [{k: v for k, v in joint.items() if k != "name"} for joint in tomllib.load(file)["joint"]]
    from .calibrate import fit

    result, acceleration = fit(args, logs[:-1], start)  # the limit chosen on the fitted episodes only

    test = logs[-1]
    model = actuatorid.simulate_arm(args.arm, result["joints"], test["t"], test["commands"], test["angles"][0], acceleration=acceleration)
    rms = lambda values: 1000 * float(np.sqrt(np.mean(values**2)))
    rows = []
    for i, joint in enumerate(result["joints"]):
        error = rms(model[:, i] - test["angles"][:, i])
        joint["values"]["heldout_mrad"] = error  # for --check later; the fit ignores it
        if np.isfinite(acceleration[i]):
            joint["values"]["acceleration"] = acceleration[i]  # a note: simulate with FirmwareRamp
        rows.append([joint["name"], f"{rms(test['commands'][:, i] - test['angles'][:, i]):.1f}", f"{error:.1f}",
                     f"{joint['values']['kp']:.1f}", ui.ms(joint["values"]["delay"])])
    print(ui.section(f"Error on the episode kept out, fitted on {len(logs) - 1} episode(s)") + "\n"
          + ui.table(["joint", "no model", "fitted", "kp", "delay"], rows, units=["", "mrad", "mrad", "N m/rad", "ms"],
                     footer=[["all joints", f"{rms(test['commands'] - test['angles']):.1f}", f"{rms(model - test['angles']):.1f}", "", ""]]))
    Path(f"{args.out}.xml").write_text(result["mujoco_xml"])
    from .sim import save_values

    save_values(result["joints"], f"{args.out}.toml")
    wrote, notes = [f"{args.out}.xml (joint and actuator lines to paste into the model)", f"{args.out}.toml (values)"], []
    if args.model:
        from .sim import write_calibrated

        copy = Path(args.model).with_name(Path(args.out).name + "_model.xml")
        delays = write_calibrated(args.model, copy, f"{args.out}.toml")
        wrote.insert(0, f"{copy} (calibrated model)")
        if any(delays):
            notes.append(("delays", f"this MuJoCo has no actuator delay: hold each command back by (s) {[round(d, 4) for d in delays]}\n"
                                    "in Python: actuatorid.DelayedCommands(delays, model.opt.timestep)"))
        else:
            notes.append(("reset", "delays included; call actuatorid.sim.prime(model, data) after each reset"))
    print(ui.section("Summary") + "\n" + ui.fields([("held-out error", f"{rms(model - test['angles']):.1f} mrad RMS (no model {rms(test['commands'] - test['angles']):.1f})"),
                                                     ("wrote", "\n".join(wrote)), *notes,
                                                     ("next", f"actuatorid-lerobot <a new recording>.parquet --check {args.out}.toml   (later: has a joint got worse?)")]))


if __name__ == "__main__":
    raise SystemExit(main())
