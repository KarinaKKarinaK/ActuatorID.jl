"""Calibrate an arm's actuators from a few recorded logs, in one command.

    actuatorid-calibrate LOG [LOG ...] --out my_arm [--model so101_new_calib.xml]
    actuatorid-calibrate --record /dev/ttyACM0 --out my_arm      # records the logs first (SO-100, SO-101)
    actuatorid-calibrate --record /dev/ttyUSB0 --servos dynamixel --out my_arm   # Koch v1.1, not run on hardware
    actuatorid-calibrate --record /dev/ttyACM0 --lerobot-robot so101_follower --lerobot-id my_arm --out my_arm
    actuatorid-calibrate --hf-dataset user/repo --units degrees --episodes 0 1 2 3 --out my_arm   # a public dataset, no arm

Each LOG is a LeRobot episode file (.parquet; every episode in it is used) or a CSV with the
columns t, command_<joint> and angle_<joint>, angles in radians from the model's zero. The last
log is kept out of the fit and scored. --hf-dataset reads an SO-100 or SO-101 dataset from the
Hugging Face Hub instead (see actuatorid.hub); the last episode is kept out.
The acceleration limit is chosen on the fitted logs.

Writes my_arm.toml (the values), my_arm_ranges.toml (domain randomization ranges from the
fit's error bars and, with 3 or more logs to fit on, the spread between logs fitted alone), my_arm.xml (MuJoCo actuators), my_arm_isaaclab.py, my_arm_mjlab.py and my_arm_genesis.py
(actuator configs), and with --model a calibrated copy of the model.

With --lerobot-id the arm's LeRobot calibration is read (see actuatorid.lerobot): servo ids,
a check that the arm on the port is the one calibrated, and --range-deg for LeRobot files.

With --compare library:sts3215-follower (or any values file) the table also scores those
values, unfitted, on the log kept out: how much this arm gains from its own fit. With
--compare model.xml (such as so101_new_calib.xml or MuJoCo Menagerie's so101.xml) it replays
that log in MuJoCo with the model as it is instead: the stock model's error.

With --actuator firmware the arm is fitted with the firmware-emulating model instead: the STS3215's own
position loop, controller from the registers (--registers FILE to override the SO-101 follower's), only
the motor and friction fitted. It writes my_arm.toml only: that model has no MuJoCo or Isaac Lab form
(benchmark/results/firmware.md).

Record varied logs: on our two SO-101s, six logs over three poses cut the held-out error by
13 to 31% against three logs at one pose (hardware/results/more_logs.md).
"""

import argparse
import sys
import tomllib
from pathlib import Path

import numpy as np

from . import ui
from .lerobot import LEROBOT_TYPES, calibration_file, episodes, range_degrees, read_calibration

HERE = Path(__file__).parent


def read_logs(paths, names, units="degrees", range_deg=None, volts=False):
    """Logs for `fit_arm` from LeRobot parquet files and CSVs, in the order given. With `volts=True` a CSV
    with a voltage_<joint> column for every joint also gives `volts`, for `fit_firmware`.

    Example:

        from actuatorid.calibrate import read_logs

        names = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
        logs = read_logs(["file-000.parquet", "steps.csv"], names)
        logs[0].keys()                        # dict_keys(['t', 'commands', 'angles']), rad
    """
    logs = []
    for path in paths:
        if str(path).endswith(".parquet"):
            logs += episodes(path, units, range_deg)
            continue
        data = np.genfromtxt(path, delimiter=",", names=True)
        missing = [f"{kind}_{n}" for kind in ("command", "angle") for n in names if f"{kind}_{n}" not in data.dtype.names]
        if missing:
            raise ValueError(f"{path}: no columns {', '.join(missing)}")
        # t as written, as Julia's load_log_matrix reads it: shifting it to start at 0 changes the round-off, which the
        # short screen of the acceleration limit amplifies (it flipped the leader's pick between none and 80)
        logs.append({"t": data["t"], "commands": np.column_stack([data[f"command_{n}"] for n in names]),
                     "angles": np.column_stack([data[f"angle_{n}"] for n in names])})
        if volts and all(f"voltage_{n}" in data.dtype.names for n in names):
            logs[-1]["volts"] = np.column_stack([data[f"voltage_{n}"] for n in names])
    return logs


# on CursedRock17/so101_teleop_vials_rack_real, no limit and 40 on wrist_flex finish 0.1 mrad apart (73.2, 73.3), runs pick
# either, and wrist_flex's delay is 50 or 23 ms with it; 2% of the error left is well above that and well below a real choice
NEAR_TIE = 0.02


def near_tie(finished, names, margin=NEAR_TIE):
    """A note when the two acceleration limits fitted to the end leave errors within `margin` of each other, else None.

    `finished` is fit_arm's "finished": (limit per joint, error left on the fitted logs) pairs, best first.

    Example:

        >>> from actuatorid.calibrate import near_tie
        >>> inf = float("inf")
        >>> near_tie([([40.0, 40.0], 0.0050), ([inf, inf], 0.0080)], ["elbow_flex", "wrist_flex"]) is None
        True
        >>> near_tie([([40.0, 40.0], 0.0050), ([inf, inf], 0.00505)], ["elbow_flex", "wrist_flex"])[:46]
        'the acceleration limit is a near tie: after th'
    """
    from .sim import describe_acceleration

    if len(finished) < 2:
        return None
    (best, low), (other, high) = sorted(finished, key=lambda pair: pair[1])[:2]
    if high - low > margin * low:
        return None
    joints = [n for n, a, b in zip(names, best, other) if a != b]
    return (f"the acceleration limit is a near tie: after the full fit {describe_acceleration(best)} leaves {1000 * low:.1f} mrad on the fitted logs, "
            f"{describe_acceleration(other)} {1000 * high:.1f}. The delays and gains of {', '.join(joints)} may change with it; "
            f"rerun with --acceleration {describe_acceleration(other)} to compare")


def outside_range(model, names, angles, margin=0.05):
    """Share of the samples of each joint (columns of `angles`, rad) past the MuJoCo model's joint range by more than
    `margin` rad; None for a joint the model leaves unlimited.

    Example:

        from actuatorid.calibrate import outside_range

        model = mujoco.MjModel.from_xml_path("so101_new_calib.xml")
        outside_range(model, names, logs[0]["angles"])   # [0.0, 0.0, 0.12, ...]: 12% past the elbow's range
    """
    ids = [model.joint(n).id for n in names]
    low, high = model.jnt_range[ids].T
    shares = ((angles < low - margin) | (angles > high + margin)).mean(0)
    return [float(share) if model.jnt_limited[i] else None for i, share in zip(ids, shares)]


def parse_acceleration(value):
    """--acceleration as fit_arm takes it: None, "fit", one limit, or one per joint ("none/none/40").

    Example:

        >>> from actuatorid.calibrate import parse_acceleration
        >>> parse_acceleration("none"), parse_acceleration("fit"), parse_acceleration("40")
        (None, 'fit', 40.0)
        >>> parse_acceleration("none/40")
        [None, 40.0]
    """
    if value in (None, "none", "fit"):
        return None if value != "fit" else "fit"
    words = value.split("/")
    limits = [None if w == "none" else float(w) for w in words]
    return limits if len(words) > 1 else limits[0]


def fit(args, logs, start):
    """The fit and the acceleration limit of every joint, chosen in Julia on these logs if `args.acceleration` is "fit".

    Example:

        from actuatorid.calibrate import fit

        result, acceleration = fit(args, logs, start)   # args from the actuatorid-calibrate parser
        acceleration                                    # limit per joint, inf for none
    """
    import actuatorid
    from .sim import describe_acceleration

    ui.start_julia()
    prior = 0.0
    if getattr(args, "teleop", False) and len(logs) >= 2 and sample_rate(logs) <= TELEOP_RATE:
        start, prior = teleop_start(args, logs, start)
    choose = args.acceleration == "fit"
    with ui.progress(f"fitting {len(logs)} log(s)" + (", choosing the acceleration limit" if choose else "")):
        result = actuatorid.fit_arm(args.arm, logs, start, window=10.0, iterations=40, acceleration=parse_acceleration(args.acceleration),
                                    prior=prior)
    if result["tried"]:
        ui.info(ui.labelled("acceleration", f"{describe_acceleration(result['acceleration'])} rad/s^2 chosen; quick screen, error on the fitted logs (mrad): "
                + ", ".join(f"{describe_acceleration(a)} {1000 * e:.1f}" for a, e in result["tried"])))
        note = near_tie(result.get("finished", []), [j["name"] for j in result["joints"]])
        if note:
            ui.note(note)
    return result, result["acceleration"]


PRIORS = (0.0, 0.001, 0.003, 0.01, 0.03)  # rad, the weights tried by teleop_start
TELEOP_RATE = 90.0  # Hz: at or below, a Hub dataset is teleoperation (30 to 60 fps), where the community start helps


def sample_rate(logs):
    """Median samples per second over all logs.

    Example:

        >>> import numpy as np
        >>> from actuatorid.calibrate import sample_rate
        >>> round(sample_rate([{"t": np.arange(0, 2, 1 / 30)}]))
        30
    """
    import numpy as np

    return float(1.0 / np.median(np.concatenate([np.diff(np.asarray(log["t"], dtype=float)) for log in logs])))


def teleop_start(args, logs, start):
    """For a Hub (teleoperation) dataset: the community entry of the servos (library:sts3215-community, or
    library:koch-community with args.servos dynamixel) as the start, and the weight of the prior toward it that does best
    when all logs but the last are fitted and the last one scored. The log kept out of the whole fit is not used. On 60
    public SO-101 arms this beat both the plain fit and the community values (benchmark/results/teleop_prior.md, median
    held-out error 21.6 mrad against 23.2 and 29.1), on 40 Koch arms 37.3 against 40.2 and 42.2
    (benchmark/results/koch_prior.md).

    Example:

        start, prior = teleop_start(args, logs[:-1], start)   # logs fitted; prior in rad, one of PRIORS
    """
    import numpy as np

    import actuatorid
    from .sim import load_values

    name = "library:koch-community" if getattr(args, "servos", "feetech") == "dynamixel" else "library:sts3215-community"
    community = load_values(name)
    if list(community) != list(args.joint_names):  # another arm: keep its own start
        return start, 0.0
    start = [{k: v for k, v in community[n].items() if k != "acceleration"} for n in args.joint_names]
    train, check = logs[:-1], logs[-1]
    errors = []
    with ui.progress(f"choosing the prior toward {name} ({len(PRIORS)} weights)"):
        for weight in PRIORS:
            r = actuatorid.fit_arm(args.arm, train, start, window=10.0, iterations=40, acceleration=parse_acceleration(args.acceleration),
                                   prior=weight)
            angles = actuatorid.simulate_arm(args.arm, r["joints"], check["t"], check["commands"], check["angles"][0], acceleration=r["acceleration"])
            errors.append(float(np.sqrt(np.mean((angles - check["angles"]) ** 2))))
    prior = PRIORS[int(np.argmin(errors))]
    ui.info(ui.labelled("start", f"{name}, prior {prior} rad (error on the last fitted log, mrad: "
                        + ", ".join(f"{w} {1000 * e:.1f}" for w, e in zip(PRIORS, errors)) + ")"))
    return start, prior


def fit_each(args, logs, joints, acceleration):
    """Each log fitted alone from the joint fit's values, with its acceleration limit, for `ranges.from_logs`.

    All at once and without standard errors. They start near their optimum, so they stop once a step gains
    less than 1e-6 of the error: on the 2026-12-15 leader logs a quarter of the time, ranges within 1.4%.

    Example:

        from actuatorid.calibrate import fit_each

        each = fit_each(args, logs, result["joints"], acceleration)
        len(each) == len(logs)                # True: one list of joints per log
    """
    import actuatorid

    start = [joint["values"] for joint in joints]
    with ui.progress(f"fitting {len(logs)} logs one by one, for the ranges"):
        return [fit["joints"] for fit in actuatorid.fit_arm(args.arm, logs, start, window=10.0, iterations=40, acceleration=acceleration,
                                                             tolerance=1e-6, errors=False, separately=True)]


EXAMPLES = """examples:
  actuatorid calibrate --hf-dataset user/repo --model so101
  actuatorid calibrate a.csv b.csv c.csv d.csv --out my_arm --model so101
  actuatorid calibrate --record /dev/ttyACM0 --out my_arm"""


@ui.command
def main(argv=None, keep=None):
    """Command line entry point of `actuatorid-calibrate`: record or read logs, fit the arm and write the calibrated model. Run with `--help` for every option.

    `keep`, a dict, gets the parsed arguments, the logs, the fit and the acceleration limits, for commands built on
    this one (`actuatorid-passport`, `actuatorid-drift`).

    Example:

        actuatorid-calibrate --record /dev/ttyACM0 --out my_arm --model so101_new_calib.xml

        from actuatorid.calibrate import main
        state = {}
        main(["a.csv", "b.csv", "c.csv", "--out", "my_arm"], keep=state)
        state["result"]["joints"][0]["stderr"]["delay"]   # s
    """
    parser = ui.ArgumentParser(description=__doc__.split("\n")[0], epilog=EXAMPLES, quiet=True, julia=True)
    data = parser.add_argument_group("input (logs, a Hugging Face dataset or a recording)")
    rec = parser.add_argument_group("recording")
    fitting = parser.add_argument_group("model")
    output = parser.add_argument_group("output")
    parser.add_argument("logs", nargs="*", help="LeRobot .parquet files or CSVs; the last log is the test")
    rec.add_argument("--record", metavar="PORT", nargs="?", const="", default=None, help="record the logs first from the arm on this serial port; "
                     "see actuatorid.record (without PORT: list the ports found)")
    rec.add_argument("--telemetry", action="store_true", help="with --record on Feetech servos, also log speed, load, voltage, current and "
                        "temperature every tick (a longer read each tick; not yet checked to leave the fit unchanged)")
    rec.add_argument("--servos", choices=["feetech", "dynamixel"], default="feetech",
                        help="with --record: feetech (SO-100, SO-101, default) or dynamixel (Koch v1.1, X series; not run on hardware); "
                        "with --hf-dataset: dynamixel reads a Koch dataset")
    rec.add_argument("--yes", action="store_true", help="with --record, start moving without asking")
    rec.add_argument("--quick", action="store_true", help="with --record: one pose, under a minute of motion, for a drift check with --compare "
                        "against an earlier fit; wider error bars than the full plan")
    output.add_argument("--out", default=None, help="path of the files to write, without the ending (default: the dataset's name, or my_arm)")
    output.add_argument("--model", default=None, help="MuJoCo model of the arm: also write a calibrated copy, next to the values. so101 downloads "
                        "the official one once (TheRobotStudio/SO-ARM100, Apache-2.0); or a path to a model file")
    fitting.add_argument("--arm", default=None, help="description of the links: a file, so101, so100, lekiwi, koch (default: so101, or koch with --servos dynamixel), or any arm's "
                         "MuJoCo model (.xml): every hinge joint an actuator drives, from a neutral start, and the model's calibrated copy")
    fitting.add_argument("--start", default=None, help="starting values (default: a neutral servo in every joint of that arm)")
    fitting.add_argument("--acceleration", default="fit", help="acceleration limit, rad/s^2, one per joint as 'none/none/40/...', 'none', or 'fit' (default) to choose it on the fitted logs")
    data.add_argument("--hf-dataset", metavar="REPO", default=None, help="fit a LeRobot dataset of an SO-100 or SO-101 (or a Koch, with --servos dynamixel) on the Hugging Face Hub, "
                        "such as user/repo, instead of logs; needs --units and pip install 'actuatorid[lerobot]'")
    data.add_argument("--episodes", type=int, nargs="+", default=None, help="with --hf-dataset: episodes to use (default: 0 to 3); the last is the test")
    data.add_argument("--units", choices=["auto", "degrees", "normalized"], default="auto", help="for LeRobot files and --hf-dataset: auto (default, "
                        "read from the data as actuatorid check does), degrees (use_degrees, or LeRobot before 0.2) or normalized (-100 to 100, "
                        "LeRobot 0.2 and later's default)")
    data.add_argument("--calibration", choices=["auto", "old", "new"], default="auto", help="with --hf-dataset: LeRobot's calibration "
                        "convention; old (before 0.2, arm stretched out = 0) is mapped to the model's zeros. auto (default) maps only when "
                        "the joint names and the data both say old, and prints what it did")
    data.add_argument("--range-deg", type=float, nargs="+", default=None, help="for normalized LeRobot files: calibrated range of the joints, "
                        "one value or one per joint; a wrong range scales the angles and so the fitted stiffness and gains, not the delay")
    output.add_argument("--dt", type=float, default=0.005, help="physics step of the Isaac Lab, mjlab and Genesis simulations, s")
    data.add_argument("--lerobot-id", default=None, help="the arm's --robot.id (or --teleop.id) in LeRobot: read its calibration")
    data.add_argument("--lerobot-robot", choices=list(LEROBOT_TYPES), default="so101_follower", help="with --lerobot-id: the LeRobot type of the arm")
    data.add_argument("--calibration-dir", default=None, help="with --lerobot-id: LeRobot's --robot.calibration_dir, if one was given")
    fitting.add_argument("--compare", metavar="VALUES|MODEL.xml", default=None, help="also score these values on the log kept out, unfitted: a values file "
                        "or a library entry such as library:sts3215-follower, to see how far they are from this arm; or a MuJoCo model "
                        ".xml (or so101, downloaded once), replayed as it is (needs mujoco)")
    fitting.add_argument("--actuator", choices=["pd", "firmware"], default="pd", help="pd (default): the delayed PD model, exported to "
                        "MuJoCo and Isaac Lab; firmware: the STS3215's own position loop with its registers, only the motor fitted, a little "
                        "closer on SO-101 logs and able to predict a register change without a refit, but not exportable (Feetech only)")
    fitting.add_argument("--registers", metavar="FILE", default=None, help="with --actuator firmware: a TOML of servo registers (P, D, bias, "
                        "dead_cw, dead_ccw, torque_limit, acceleration, one value per joint) in place of the SO-101 follower's")
    output.add_argument("--ranges-k", type=float, default=2.0, help="width of the ranges file, in standard errors each side; 0 skips it")
    output.add_argument("--ranges-per-log", action=argparse.BooleanOptionalAction, default=True,
                        help="with 3 or more logs to fit on, also fit each alone and widen the ranges to hold the spread between them (default; "
                        "about a fifth more time)")
    args = parser.parse_args(argv)
    ui.header("actuatorid calibrate")
    if args.record == "":
        from .record import port_list

        ui.fail("--record needs the arm's serial port", f"{port_list()}; then: actuatorid calibrate --record PORT")
    from .arms import resolve

    if str(args.arm).endswith(".xml"):
        args.model = args.model or args.arm  # an arm given by its MJCF: write the calibrated copy of that model too
    args.arm, start_file = resolve(args.arm, args.servos)
    # a Hub dataset is teleoperation, which leaves values flat: start at the community values, with a prior toward them
    args.teleop = bool(args.hf_dataset) and not args.start
    args.start = args.start or start_file
    if args.quick:
        if not args.record:
            parser.error("--quick goes with --record PORT")
        args.ranges_per_log = False  # a check, not a fit to keep: skip the per-log fits
    if args.hf_dataset and args.servos != "feetech" and args.arm.name != "koch.toml":
        parser.error("--hf-dataset with --servos dynamixel reads Koch datasets only (--arm koch)")
    if args.registers and args.actuator != "firmware":
        parser.error("--registers goes with --actuator firmware")
    if args.actuator == "firmware":
        from .sim import FIRMWARE_ONLY

        if args.servos != "feetech":
            parser.error("--actuator firmware models Feetech STS3215 servos only")
        if args.model:
            parser.error(f"--actuator firmware cannot write a calibrated MuJoCo model: {FIRMWARE_ONLY}")
        if args.acceleration != "fit":
            parser.error("--actuator firmware takes the acceleration ramp from the registers (acceleration in --registers), not --acceleration")
        if args.registers and not Path(args.registers).exists():
            parser.error(f"--registers {args.registers}: no such file")
    if args.units == "normalized" and args.range_deg is None and not args.lerobot_id:
        parser.error("--units normalized needs --range-deg or --lerobot-id")
    if args.model:
        try:
            import mujoco  # noqa: F401
        except ImportError:
            parser.error("--model needs MuJoCo: pip install 'actuatorid[mujoco]'")
    from .models import resolve as resolve_model

    if args.model:
        args.model = resolve_model(args.model)
    if args.compare:
        args.compare = resolve_model(args.compare)
    if not args.out:
        import re

        args.out = re.sub(r"\W+", "_", args.hf_dataset.split("/")[-1]).strip("_") if args.hf_dataset else "my_arm"
        ui.info(ui.labelled("output", f"{args.out}.toml and the files next to it, in this folder (no --out given)"))
    with open(args.start, "rb") as file:
        joints = tomllib.load(file)["joint"]
    names = [j["name"] for j in joints]
    args.joint_names = names
    start = [{k: v for k, v in j.items() if k != "name"} for j in joints]
    if (bool(args.record) + bool(args.logs) + bool(args.hf_dataset)) != 1:
        parser.error("give either logs, --record PORT or --hf-dataset REPO")
    calibration = None
    if args.lerobot_id:
        if args.servos != "feetech":
            parser.error("--lerobot-id reads SO-100 and SO-101 calibrations only")
        try:
            path = calibration_file(args.lerobot_robot, args.lerobot_id, args.calibration_dir)
            calibration = read_calibration(path, names)
        except (OSError, ValueError) as problem:
            parser.error(str(problem))
        ui.info(f"LeRobot calibration: {path}, servo ids {[calibration[n]['id'] for n in names]}")
        args.range_deg = args.range_deg or range_degrees(calibration)
    if args.record:
        from .record import PLAN, QUICK, record

        plan = QUICK if args.quick else PLAN
        if sys.platform != "win32" and args.record.startswith("/dev/") and not Path(args.record).exists():
            from .record import port_list as ports

            raise ui.UserError(f"no serial port {args.record}", ports())
        moving = sum(seconds for *_, seconds in plan)
        print(f"the arm on {args.record} will move around {len({p for p, *_ in plan})} pose(s) for about {moving // 60 + 1} minute(s); clear the space around it and stay next to it", file=sys.stderr)
        if not args.yes:
            try:
                answer = input("start? [y/N] ")
            except EOFError:  # no one at the keyboard (a pipe or a script): do not move the arm
                raise ui.UserError("no answer to 'start?', so the arm did not move", "run it in a terminal, or add --yes") from None
            if answer.strip().lower() != "y":
                return 1
        try:
            args.logs = [str(p) for p in record(args.record, f"{args.out}_logs", names=names, servos=args.servos, **({"plan": QUICK} if args.quick else {}), **({"telemetry": True} if args.telemetry else {}),
                                                **({"calibration": calibration} if calibration else {}))]
        except (OSError, RuntimeError) as problem:  # a wrong port, no power, a joint held back
            if isinstance(problem, RuntimeError):
                ui.fail(f"recording stopped: {problem}", code=1)
            from .record import port_list

            ui.fail(f"recording stopped: {problem}", f"{port_list()}; then: actuatorid calibrate --record PORT")
    if args.hf_dataset:
        from .hub import logs as hub_logs

        found = {}
        try:
            logs = hub_logs(args.hf_dataset, names, args.units, args.range_deg, args.episodes, args.calibration, found)
        except ValueError as problem:
            parser.error(str(problem))
        if found:
            args.units = f"{found['units']}, read from the data" + ("" if found["proven"] else " (not proven: give --units to be sure)")
    else:
        if args.units == "auto":
            parquets = [p for p in args.logs if str(p).endswith(".parquet")]
            if parquets:
                from .check import infer_units, load_parquets

                raw, raw_names, _ = load_parquets(parquets)
                units, proven, _ = infer_units(raw, raw_names)
                if units == "normalized" and args.range_deg is None:
                    ui.fail("the LeRobot files look normalized (-100 to 100)", "give --range-deg or --lerobot-id, or --units degrees if they are degrees")
                args.units, shown = units, f"{units}, read from the data" + ("" if proven else " (not proven: give --units to be sure)")
            else:
                args.units, shown = "degrees", None
        else:
            shown = None
        try:
            logs = read_logs(args.logs, names, args.units, args.range_deg, volts=args.actuator == "firmware")
            args.units = shown or args.units
        except (OSError, ValueError) as problem:
            message, hint = ui.problem(problem)
            ui.fail(message, hint or "a CSV log needs the columns t, command_<joint> and angle_<joint>, in radians from the model's zero")
    if len(logs) < 2:
        parser.error("need at least two logs: one to fit, one to test")
    if len(logs) < 4:
        ui.note(f"{len(logs) - 1} log(s) to fit on; three or more, over several poses, predict the arm better")

    reference = stock = None
    if args.compare and args.compare.lower().endswith(".xml"):
        try:
            import mujoco
        except ImportError:
            parser.error("--compare with a MuJoCo model needs MuJoCo: pip install 'actuatorid[mujoco]'")
        from .sim import motors

        try:
            stock = mujoco.MjModel.from_xml_path(args.compare)
            motors(stock, names)
        except ValueError as problem:
            parser.error(f"--compare {args.compare}: {problem}")
    elif args.compare:
        from .sim import load_values

        try:
            reference = load_values(args.compare)
            missing = [n for n in names if n not in reference]
            if missing:
                parser.error(f"--compare {args.compare} has no values for {', '.join(missing)}")
        except (OSError, ValueError) as problem:
            parser.error(str(problem))

    import actuatorid  # starts Julia, so only after the arguments are checked
    from .sim import describe_acceleration

    if args.actuator == "firmware":
        return firmware(args, logs, start, names, reference, stock)

    result, acceleration = fit(args, logs[:-1], start)
    per_log = fit_each(args, logs[:-1], result["joints"], acceleration) if args.ranges_k > 0 and args.ranges_per_log and len(logs) > 3 else None

    test = logs[-1]
    other = outside = None
    with ui.progress("scoring the log kept out"):
        model = actuatorid.simulate_arm(args.arm, result["joints"], test["t"], test["commands"], test["angles"][0], acceleration=acceleration)
        if stock is not None:
            from .sim import replay

            other = replay(stock, names, test["t"], test["commands"], test["angles"][0])
            outside = [n for n, out in zip(names, outside_range(stock, names, test["angles"])) if out is not None and out > 0.05]
        elif reference is not None:
            ramp = [reference[n].get("acceleration", np.inf) for n in names]
            other = actuatorid.simulate_arm(args.arm, [reference[n] for n in names], test["t"], test["commands"], test["angles"][0], acceleration=ramp)
        community = score_community(args, names, test)
    if outside:
        ui.note(f"{', '.join(outside)} spend over 5% of the log kept out past the joint range of {Path(args.compare).name}: the log's zero is "
                "probably not the model's (LeRobot before 0.2 calibrated other zeros), so the stock column is not a fair score")
    label = "stock" if stock is not None else Path(args.compare).stem if args.compare else None
    for i, joint in enumerate(result["joints"]):
        joint["values"]["heldout_mrad"] = rms(model[:, i] - test["angles"][:, i])
        if np.isfinite(acceleration[i]):
            joint["values"]["acceleration"] = acceleration[i]  # a note: simulate with actuatorid.FirmwareRamp
    print(results_table(result["joints"], test, model, other, label, community, "kp", "N m/rad", lambda v: f"{v['kp']:.1f}",
                        f"Error on the log kept out ({Path(str(args.logs[-1])).name if args.logs else 'the last episode'}), fitted on {len(logs) - 1} log(s)"))
    unpinned = not_pinned_line(result["joints"])
    if unpinned:
        print(unpinned)
    if reference is not None:
        from . import drift

        print(ui.section(f"Values against {args.compare}") + "\n" + drift.table(drift.compare(result["joints"], reference))
              + "\n(drift: a change beyond 2 standard errors of this fit, and above 15%, or 3 ms for the delay)")

    from . import ranges
    from .export import genesis, isaaclab, mjlab
    from .sim import save_values

    out = Path(args.out)
    writing = ui.progress("writing files")
    writing.__enter__()
    save_values(result["joints"], f"{out}.toml")
    Path(f"{out}.xml").write_text(result["mujoco_xml"])
    Path(f"{out}_isaaclab.py").write_text(isaaclab(f"{out}.toml", args.dt))
    Path(f"{out}_mjlab.py").write_text(mjlab(f"{out}.toml", args.dt))
    Path(f"{out}_genesis.py").write_text(genesis(f"{out}.toml", args.dt))
    wrote = [f"{out}.toml (values)", f"{out}.xml (MuJoCo actuators)", f"{out}_isaaclab.py, {out}_mjlab.py, {out}_genesis.py"]
    if args.ranges_k > 0:
        spread = ranges.from_logs(result["joints"], per_log, args.ranges_k) if per_log else ranges.from_fit(result["joints"], args.ranges_k)
        ranges.save(spread, f"{out}_ranges.toml", args.ranges_k, per_log=bool(per_log))
        wrote.append(f"{out}_ranges.toml (domain randomization: -/+ {args.ranges_k:g} std. errors"
                     + (f", widened to the spread of {len(per_log)} logs fitted alone)" if per_log else ")"))
    ramp = None
    if np.isfinite(acceleration).any():
        ramp = (f"{describe_acceleration(acceleration)} rad/s^2; in MuJoCo pass commands through "
                f"actuatorid.FirmwareRamp(acceleration_limits('{out}.toml'), ...)")
    delays_note = None
    if args.model:
        from .sim import write_calibrated

        from .models import mesh_folder

        meshes = mesh_folder(args.model)
        copy = Path(f"{out}_model.xml") if meshes else Path(args.model).with_name(out.name + "_model.xml")
        delays = write_calibrated(args.model, copy, f"{out}.toml")
        if meshes:  # a downloaded model: the copy sits next to the values, its meshes stay in the cache
            import re

            copy.write_text(re.sub(r'meshdir="[^"]*"', f'meshdir="{meshes}"', copy.read_text(), count=1))
        wrote.insert(0, f"{copy} (calibrated model" + (")" if any(delays) else ", delays included)"))
        if any(delays):
            delays_note = f"this MuJoCo has no actuator delay: hold commands back by (s) {[round(d, 4) for d in delays]}"
    writing.__exit__(None, None, None)
    print(summary(result["joints"], test, model, other, label, community, wrote,
                  [("units", args.units if args.hf_dataset or any(str(p).endswith(".parquet") for p in args.logs or []) else None),
                   ("acceleration", ramp), ("delays", delays_note)],
                  None if keep is not None else f"actuatorid passport <same input> --out {out}   (a page to keep or share)\n"
                                                f"later: actuatorid drift {out}.toml --logs <new logs>   (has the arm changed?)"))
    if keep is not None:
        keep.update(args=args, logs=logs, names=names, result=result, acceleration=acceleration, calibration=calibration)


def rms(error):
    """RMS of an error in rad, in mrad."""
    return 1000 * float(np.sqrt(np.mean(error**2)))


def score_community(args, names, test):
    """The angles library:sts3215-community predicts on the log kept out, or None off the SO-100/SO-101 joints."""
    from .library import get

    if args.servos != "feetech":
        return None
    library = get("sts3215", "community")
    if not all(n in library for n in names):
        return None
    import actuatorid

    ramp = [library[n].get("acceleration", np.inf) for n in names]
    angles = actuatorid.simulate_arm(args.arm, [library[n] for n in names], test["t"], test["commands"], test["angles"][0], acceleration=ramp)
    return angles


def results_table(joints, test, model, other, label, community, key, unit, show, title):
    """The held-out error per joint against no model, the compared values or stock model and the community values, as a table."""
    angles, commands = test["angles"], test["commands"]
    columns = [("no model", commands), ("fitted", model)] + ([(label, other)] if other is not None else []) + ([("community", community)] if community is not None else [])
    every = no_error_bars(joints)

    def pinned(joint, name, text):
        return text if every else ui.not_pinned(joint["values"].get(name), joint.get("stderr", {}).get(name, 0.0), text)

    body = [[joint["name"]] + [f"{rms(sim[:, i] - angles[:, i]):.1f}" for _, sim in columns]
            + [pinned(joint, key, show(joint["values"])), pinned(joint, "delay", f"{1000 * joint['values']['delay']:.0f}")]
            for i, joint in enumerate(joints)]
    total = [["all joints"] + [f"{rms(sim - angles):.1f}" for _, sim in columns] + ["", ""]]
    return ui.section(title) + "\n" + ui.table(["joint"] + [c for c, _ in columns] + [key, "delay"], body,
                                                units=[""] + ["mrad"] * len(columns) + [unit, "ms"], footer=total)


def no_error_bars(joints):
    """True when every fitted value of every joint has an infinite standard error: no error bars at all for this fit."""
    errors = [e for j in joints for e in j.get("stderr", {}).values() if e == e]
    return bool(errors) and all(e == float("inf") for e in errors)


def not_pinned_line(joints):
    """One line naming the fitted values the logs do not pin down (an infinite standard error), and how to pin them, or None.

    Example:

        >>> from actuatorid.calibrate import not_pinned_line
        >>> not_pinned_line([{"name": "gripper", "stderr": {"delay": float("inf"), "kp": 0.4}}])[:33]
        'not pinned: gripper delay. These '
    """
    if no_error_bars(joints):
        return ("error bars: none for this fit, the logs do not pin the values together (often teleoperation at 30 fps); "
                "the numbers above are the best fit. Faster moves, or --record, give error bars.")
    found = {j["name"]: [key for key, error in j.get("stderr", {}).items() if error == float("inf")] for j in joints}
    found = [f"{name} {'/'.join(keys)}" for name, keys in found.items() if keys]
    if not found:
        return None
    return (f"not pinned: {', '.join(found)}. These logs do not fix them (a delay at its bound, a limit never reached, or speed "
            "damping that trades against friction); faster moves or a load on the joint pin them. The values file keeps the fitted number.")


def summary(joints, test, model, other, label, community, wrote, extra, next_step):
    """The closing block: the held-out error against the others, the files written, notes and the command to run next."""
    angles = test["angles"]
    against = [f"no model {rms(test['commands'] - angles):.1f}"] + ([f"{label} {rms(other - angles):.1f}"] if other is not None else []) \
        + ([f"community {rms(community - angles):.1f}"] if community is not None else [])
    return ui.section("Summary") + "\n" + ui.fields([("held-out error", f"{rms(model - angles):.1f} mrad RMS ({', '.join(against)})"),
                                                     ("wrote", "\n".join(wrote)), *extra, ("next", next_step)])


def firmware(args, logs, start, names, reference=None, stock=None):
    """`actuatorid-calibrate --actuator firmware`: fit the firmware model, score it on the log kept out and write its values file.

    Example:

        actuatorid-calibrate logs/*.csv --actuator firmware --out my_arm   # writes my_arm.toml only
    """
    import actuatorid
    from .sim import FIRMWARE_ONLY, FIRMWARE_SIM

    ui.start_julia()
    with ui.progress(f"fitting the firmware model on {len(logs) - 1} log(s)"):
        result = actuatorid.fit_firmware(args.arm, logs[:-1], start, registers=args.registers, window=10.0, iterations=40)
    test = logs[-1]
    model = actuatorid.simulate_firmware(args.arm, result["joints"], test["t"], test["commands"], test["angles"][0], registers=result["registers"],
                                         volts=test.get("volts"))
    other = None
    if stock is not None:
        from .sim import replay

        other = replay(stock, names, test["t"], test["commands"], test["angles"][0])
    elif reference is not None:
        ramp = [reference[n].get("acceleration", np.inf) for n in names]
        other = actuatorid.simulate_arm(args.arm, [reference[n] for n in names], test["t"], test["commands"], test["angles"][0], acceleration=ramp)
    label = "stock" if stock is not None else Path(args.compare).stem if args.compare else None
    print(results_table(result["joints"], test, model, other, label, None, "tau", "N m", lambda v: f"{v['tau']:.2f}",
                        f"Firmware model: error on the log kept out, fitted on {len(logs) - 1} log(s)"))
    out = Path(args.out)
    actuatorid.save_firmware(result, f"{out}.toml")
    print(summary(result["joints"], test, model, other, label, None, [f"{out}.toml (firmware model: simulate with actuatorid.simulate_firmware)"],
                  [("not written", f".xml, Isaac Lab, mjlab, Genesis and ranges files: {FIRMWARE_ONLY}. {FIRMWARE_SIM}")], None))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
