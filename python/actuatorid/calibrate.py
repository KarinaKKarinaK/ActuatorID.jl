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
import tomllib
from pathlib import Path

import numpy as np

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
        logs.append({"t": data["t"] - data["t"][0], "commands": np.column_stack([data[f"command_{n}"] for n in names]),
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
        'note: the acceleration limit is a near tie: 40'
    """
    from .sim import describe_acceleration

    if len(finished) < 2:
        return None
    (best, low), (other, high) = sorted(finished, key=lambda pair: pair[1])[:2]
    if high - low > margin * low:
        return None
    joints = [n for n, a, b in zip(names, best, other) if a != b]
    return (f"note: the acceleration limit is a near tie: {describe_acceleration(best)} leaves {1000 * low:.1f} mrad on the fitted logs, "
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

    result = actuatorid.fit_arm(args.arm, logs, start, window=10.0, iterations=40, acceleration=parse_acceleration(args.acceleration))
    if result["tried"]:
        print("acceleration limit (rad/s^2: error left on the fitted logs, mrad):",
              ", ".join(f"{describe_acceleration(a)}: {1000 * e:.1f}" for a, e in result["tried"]), "->", describe_acceleration(result["acceleration"]))
        note = near_tie(result.get("finished", []), [j["name"] for j in result["joints"]])
        if note:
            print(note)
    return result, result["acceleration"]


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
    return [fit["joints"] for fit in actuatorid.fit_arm(args.arm, logs, start, window=10.0, iterations=40, acceleration=acceleration,
                                                         tolerance=1e-6, errors=False, separately=True)]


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
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("logs", nargs="*", help="LeRobot .parquet files or CSVs; the last log is the test")
    parser.add_argument("--record", metavar="PORT", default=None, help="record the logs first from the arm on this serial port; see actuatorid.record")
    parser.add_argument("--telemetry", action="store_true", help="with --record on Feetech servos, also log speed, load, voltage, current and "
                        "temperature every tick (a longer read each tick; not yet checked to leave the fit unchanged)")
    parser.add_argument("--servos", choices=["feetech", "dynamixel"], default="feetech",
                        help="with --record: feetech (SO-100, SO-101, default) or dynamixel (Koch v1.1, X series; not run on hardware)")
    parser.add_argument("--yes", action="store_true", help="with --record, start moving without asking")
    parser.add_argument("--quick", action="store_true", help="with --record: one pose, under a minute of motion, for a drift check with --compare "
                        "against an earlier fit; wider error bars than the full plan")
    parser.add_argument("--out", required=True, help="path of the files to write, without the ending")
    parser.add_argument("--model", default=None, help="MuJoCo model of the arm: also write a calibrated copy, next to it")
    parser.add_argument("--arm", default=None, help="description of the links: a file, or so101, so100, lekiwi, koch (default: so101, or koch with --servos dynamixel)")
    parser.add_argument("--start", default=None, help="starting values (default: a neutral servo in every joint of that arm)")
    parser.add_argument("--acceleration", default="fit", help="acceleration limit, rad/s^2, one per joint as 'none/none/40/...', 'none', or 'fit' (default) to choose it on the fitted logs")
    parser.add_argument("--hf-dataset", metavar="REPO", default=None, help="fit a LeRobot dataset of an SO-100 or SO-101 on the Hugging Face Hub, "
                        "such as user/repo, instead of logs; needs --units and pip install 'actuatorid[lerobot]'")
    parser.add_argument("--episodes", type=int, nargs="+", default=None, help="with --hf-dataset: episodes to use (default: 0 to 3); the last is the test")
    parser.add_argument("--units", choices=["degrees", "normalized"], default=None, help="for LeRobot files and --hf-dataset (needed there, "
                        "the dataset does not say): degrees (use_degrees, or LeRobot before 0.2) or normalized (-100 to 100, LeRobot 0.2 and later's default)")
    parser.add_argument("--calibration", choices=["auto", "old", "new"], default="auto", help="with --hf-dataset: LeRobot's calibration "
                        "convention; old (before 0.2, arm stretched out = 0) is mapped to the model's zeros. auto (default) maps only when "
                        "the joint names and the data both say old, and prints what it did")
    parser.add_argument("--range-deg", type=float, nargs="+", default=None, help="for normalized LeRobot files: calibrated range of the joints, "
                        "one value or one per joint; a wrong range scales the angles and so the fitted stiffness and gains, not the delay")
    parser.add_argument("--dt", type=float, default=0.005, help="physics step of the Isaac Lab, mjlab and Genesis simulations, s")
    parser.add_argument("--lerobot-id", default=None, help="the arm's --robot.id (or --teleop.id) in LeRobot: read its calibration")
    parser.add_argument("--lerobot-robot", choices=list(LEROBOT_TYPES), default="so101_follower", help="with --lerobot-id: the LeRobot type of the arm")
    parser.add_argument("--calibration-dir", default=None, help="with --lerobot-id: LeRobot's --robot.calibration_dir, if one was given")
    parser.add_argument("--compare", metavar="VALUES|MODEL.xml", default=None, help="also score these values on the log kept out, unfitted: a values file "
                        "or a library entry such as library:sts3215-follower, to see how far they are from this arm; or a MuJoCo model "
                        ".xml, replayed as it is (needs mujoco)")
    parser.add_argument("--actuator", choices=["pd", "firmware"], default="pd", help="pd (default): the delayed PD model, exported to "
                        "MuJoCo and Isaac Lab; firmware: the STS3215's own position loop with its registers, only the motor fitted, a little "
                        "closer on SO-101 logs and able to predict a register change without a refit, but not exportable (Feetech only)")
    parser.add_argument("--registers", metavar="FILE", default=None, help="with --actuator firmware: a TOML of servo registers (P, D, bias, "
                        "dead_cw, dead_ccw, torque_limit, acceleration, one value per joint) in place of the SO-101 follower's")
    parser.add_argument("--ranges-k", type=float, default=2.0, help="width of the ranges file, in standard errors each side; 0 skips it")
    parser.add_argument("--ranges-per-log", action=argparse.BooleanOptionalAction, default=True,
                        help="with 3 or more logs to fit on, also fit each alone and widen the ranges to hold the spread between them (default; "
                        "about a fifth more time)")
    args = parser.parse_args(argv)
    from .arms import resolve

    args.arm, start_file = resolve(args.arm, args.servos)
    args.start = args.start or start_file
    if args.quick:
        if not args.record:
            parser.error("--quick goes with --record PORT")
        args.ranges_per_log = False  # a check, not a fit to keep: skip the per-log fits
    if args.hf_dataset and args.units is None:
        parser.error("--hf-dataset needs --units degrees or --units normalized --range-deg: LeRobot datasets do not record which")
    if args.hf_dataset and args.servos != "feetech":
        parser.error("--hf-dataset reads SO-100 and SO-101 datasets only")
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
    args.units = args.units or "degrees"
    if args.units == "normalized" and args.range_deg is None and not args.lerobot_id:
        parser.error("--units normalized needs --range-deg or --lerobot-id")
    if args.model:
        try:
            import mujoco  # noqa: F401
        except ImportError:
            parser.error("--model needs MuJoCo: pip install 'actuatorid[mujoco]'")
    with open(args.start, "rb") as file:
        joints = tomllib.load(file)["joint"]
    names = [j["name"] for j in joints]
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
        print(f"LeRobot calibration: {path}, servo ids {[calibration[n]['id'] for n in names]}")
        args.range_deg = args.range_deg or range_degrees(calibration)
    if args.record:
        from .record import PLAN, QUICK, record

        plan = QUICK if args.quick else PLAN
        moving = sum(seconds for *_, seconds in plan)
        print(f"the arm on {args.record} will move around {len({p for p, *_ in plan})} pose(s) for about {moving // 60 + 1} minute(s); clear the space around it and stay next to it")
        if not args.yes and input("start? [y/N] ").strip().lower() != "y":
            return 1
        try:
            args.logs = [str(p) for p in record(args.record, f"{args.out}_logs", names=names, servos=args.servos, **({"plan": QUICK} if args.quick else {}), **({"telemetry": True} if args.telemetry else {}),
                                                **({"calibration": calibration} if calibration else {}))]
        except (OSError, RuntimeError) as problem:  # a wrong port, no power, a joint held back
            hint = "" if isinstance(problem, RuntimeError) else "; list the ports with: ls /dev/tty.usbmodem* /dev/ttyACM*"
            parser.exit(1, f"recording stopped: {problem}{hint}\n")
    if args.hf_dataset:
        from .hub import logs as hub_logs

        try:
            logs = hub_logs(args.hf_dataset, names, args.units, args.range_deg, args.episodes, args.calibration)
        except ValueError as problem:
            parser.error(str(problem))
    else:
        logs = read_logs(args.logs, names, args.units, args.range_deg, volts=args.actuator == "firmware")
    if len(logs) < 2:
        parser.error("need at least two logs: one to fit, one to test")
    if len(logs) < 4:
        print(f"note: {len(logs) - 1} log(s) to fit on; three or more, over several poses, predict the arm better")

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
    model = actuatorid.simulate_arm(args.arm, result["joints"], test["t"], test["commands"], test["angles"][0], acceleration=acceleration)
    rms = lambda e: 1000 * float(np.sqrt(np.mean(e**2)))
    print(f"\nfitted on {len(logs) - 1} log(s); error on the log kept out, mrad RMS\n")
    other = None
    if stock is not None:
        from .sim import replay

        other = replay(stock, names, test["t"], test["commands"], test["angles"][0])
        outside = [n for n, out in zip(names, outside_range(stock, names, test["angles"])) if out is not None and out > 0.05]
        if outside:
            print(f"note: {', '.join(outside)} spend over 5% of the log kept out past the joint range of {args.compare}: the log's zero is "
                  "probably not the model's (LeRobot before 0.2 calibrated other zeros), so the stock column is not a fair score")
    elif reference is not None:
        ramp = [reference[n].get("acceleration", np.inf) for n in names]
        other = actuatorid.simulate_arm(args.arm, [reference[n] for n in names], test["t"], test["commands"], test["angles"][0], acceleration=ramp)
    label = f"{Path(args.compare).name}, stock" if stock is not None else args.compare
    extra = (" | " + label, "|---") if other is not None else ("", "")
    print(f"| Joint | No model | Fitted{extra[0]} | kp | delay, ms |\n|---|---|---{extra[1]}|---|---|")
    for i, joint in enumerate(result["joints"]):
        joint["values"]["heldout_mrad"] = rms(model[:, i] - test["angles"][:, i])
        if np.isfinite(acceleration[i]):
            joint["values"]["acceleration"] = acceleration[i]  # a note: simulate with actuatorid.FirmwareRamp
        print(f"| {joint['name']} | {rms(test['commands'][:, i] - test['angles'][:, i]):.1f} | {joint['values']['heldout_mrad']:.1f} | "
              + (f"{rms(other[:, i] - test['angles'][:, i]):.1f} | " if other is not None else "")
              + f"{joint['values']['kp']:.1f} | {1000 * joint['values']['delay']:.0f} |")
    print(f"| all joints | {rms(test['commands'] - test['angles']):.1f} | {rms(model - test['angles']):.1f} | "
          + (f"{rms(other - test['angles']):.1f} | " if other is not None else "") + "| |\n")
    if reference is not None:
        from . import drift

        print(f"values against {args.compare} (drift: a change beyond 2 standard errors of this fit, and above 15%, or 3 ms for the delay)\n\n" + drift.table(drift.compare(result["joints"], reference)) + "\n")

    from . import ranges
    from .export import genesis, isaaclab, mjlab
    from .sim import save_values

    out = Path(args.out)
    save_values(result["joints"], f"{out}.toml")
    Path(f"{out}.xml").write_text(result["mujoco_xml"])
    Path(f"{out}_isaaclab.py").write_text(isaaclab(f"{out}.toml", args.dt))
    Path(f"{out}_mjlab.py").write_text(mjlab(f"{out}.toml", args.dt))
    Path(f"{out}_genesis.py").write_text(genesis(f"{out}.toml", args.dt))
    print(f"wrote {out}.toml, {out}.xml, {out}_isaaclab.py, {out}_mjlab.py, {out}_genesis.py")
    if args.ranges_k > 0:
        spread = ranges.from_logs(result["joints"], per_log, args.ranges_k) if per_log else ranges.from_fit(result["joints"], args.ranges_k)
        ranges.save(spread, f"{out}_ranges.toml", args.ranges_k, per_log=bool(per_log))
        print(f"wrote {out}_ranges.toml: each value -/+ {args.ranges_k:g} standard errors" + (f", widened to the spread of {len(per_log)} logs fitted alone" if per_log else "")
              + ", for domain randomization")
    if np.isfinite(acceleration).any():
        print(f"the servos limit their acceleration, rad/s^2: {describe_acceleration(acceleration)}; in MuJoCo pass commands through "
              f"actuatorid.FirmwareRamp(acceleration_limits('{out}.toml'), ...)")
    if args.model:
        from .sim import write_calibrated

        copy = Path(args.model).with_name(out.name + "_model.xml")
        delays = write_calibrated(args.model, copy, f"{out}.toml")
        print(f"wrote {copy}" + (f"; this MuJoCo has no actuator delay, hold commands back by (s): {[round(d, 4) for d in delays]}" if any(delays) else ", delays included"))
    if keep is not None:
        keep.update(args=args, logs=logs, names=names, result=result, acceleration=acceleration, calibration=calibration)


def firmware(args, logs, start, names, reference=None, stock=None):
    """`actuatorid-calibrate --actuator firmware`: fit the firmware model, score it on the log kept out and write its values file.

    Example:

        actuatorid-calibrate logs/*.csv --actuator firmware --out my_arm   # writes my_arm.toml only
    """
    import actuatorid
    from .sim import FIRMWARE_ONLY, FIRMWARE_SIM

    result = actuatorid.fit_firmware(args.arm, logs[:-1], start, registers=args.registers, window=10.0, iterations=40)
    test = logs[-1]
    model = actuatorid.simulate_firmware(args.arm, result["joints"], test["t"], test["commands"], test["angles"][0], registers=result["registers"],
                                         volts=test.get("volts"))
    rms = lambda e: 1000 * float(np.sqrt(np.mean(e**2)))
    other = None
    if stock is not None:
        from .sim import replay

        other = replay(stock, names, test["t"], test["commands"], test["angles"][0])
    elif reference is not None:
        ramp = [reference[n].get("acceleration", np.inf) for n in names]
        other = actuatorid.simulate_arm(args.arm, [reference[n] for n in names], test["t"], test["commands"], test["angles"][0], acceleration=ramp)
    label = f"{Path(args.compare).name}, stock" if stock is not None else args.compare
    extra = (" | " + label, "|---") if other is not None else ("", "")
    print(f"\nfitted the firmware model on {len(logs) - 1} log(s); error on the log kept out, mrad RMS\n")
    print(f"| Joint | No model | Firmware model{extra[0]} | tau, N m | delay, ms |\n|---|---|---{extra[1]}|---|---|")
    for i, joint in enumerate(result["joints"]):
        print(f"| {joint['name']} | {rms(test['commands'][:, i] - test['angles'][:, i]):.1f} | {rms(model[:, i] - test['angles'][:, i]):.1f} | "
              + (f"{rms(other[:, i] - test['angles'][:, i]):.1f} | " if other is not None else "")
              + f"{joint['values']['tau']:.2f} | {1000 * joint['values']['delay']:.0f} |")
    print(f"| all joints | {rms(test['commands'] - test['angles']):.1f} | {rms(model - test['angles']):.1f} | "
          + (f"{rms(other - test['angles']):.1f} | " if other is not None else "") + "| |\n")
    out = Path(args.out)
    actuatorid.save_firmware(result, f"{out}.toml")
    print(f"wrote {out}.toml (firmware model: simulate with actuatorid.simulate_firmware). No .xml, Isaac Lab, mjlab, Genesis or ranges "
          f"files: {FIRMWARE_ONLY}. {FIRMWARE_SIM}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
