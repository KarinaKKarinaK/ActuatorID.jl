"""Feedforward compensation: the commands that make the fitted arm follow a path, in simulation. Command line:
`actuatorid compensate`.

    actuatorid compensate path.csv --values my_arm.toml --out commands.csv

The path is a CSV with a column `t` (s) and `command_<joint>` (rad) for every joint of the values file, as the logs
of `actuatorid calibrate --record` have them (other columns are ignored). Angles are the arm model's, as those logs
write them. The commands file has the same columns and can be played as a path.
"""

import sys

import numpy as np

from . import ui


def read_path(path, names):
    """(t, path) from a CSV with `t` and `command_<joint>` for every name, t starting at 0.

    Example:

        from actuatorid.feedforward import read_path

        t, path = read_path("mid_random1.csv", ["shoulder_pan", "shoulder_lift"])
        path.shape                                # (len(t), 2), rad
    """
    data = np.genfromtxt(path, delimiter=",", names=True)
    missing = [c for c in ["t", *(f"command_{n}" for n in names)] if c not in (data.dtype.names or ())]
    if missing:
        raise ui.UserError(f"{path} has no column {', '.join(missing)}", "the path needs t and command_<joint> for every joint of --values")
    t = np.asarray(data["t"], float)
    if len(t) < 3 or np.any(np.diff(t) <= 0):
        raise ui.UserError(f"{path}: t must rise from sample to sample, with 3 or more samples")
    return t - t[0], np.column_stack([data[f"command_{n}"] for n in names])


def write_commands(path, t, names, commands):
    """Write `t` and `command_<joint>` columns, rad, the format `read_path` reads."""
    header = "t," + ",".join(f"command_{n}" for n in names)
    np.savetxt(path, np.column_stack([t, commands]), delimiter=",", header=header, comments="", fmt="%.6f")


def report(names, raw_rmse, rmse):
    """Per joint, the simulated tracking error with the path sent as is and with the compensated commands, as a table.

    Example:

        >>> print(report(["elbow_flex"], [0.0123], [0.0031]))
          joint       path sent  compensated
                           mrad         mrad
          ----------  ---------  -----------
          elbow_flex       12.3          3.1
          ----------  ---------  -----------
          all joints       12.3          3.1
    """
    rows = [[n, ui.num(1000 * a), ui.num(1000 * b)] for n, a, b in zip(names, raw_rmse, rmse)]
    total = [["all joints", ui.num(1000 * np.sqrt(np.mean(np.square(raw_rmse)))), ui.num(1000 * np.sqrt(np.mean(np.square(rmse))))]]
    return ui.table(["joint", "path sent", "compensated"], rows, units=["", "mrad", "mrad"], footer=total)


@ui.command
def main(argv=None):
    """Command line entry point of `actuatorid compensate` (and `actuatorid-compensate`): write the commands that make the
    simulated arm follow a path, and print its tracking error with them and with the path itself. Run with `--help`.

    Example:

        actuatorid compensate path.csv --values my_arm.toml --out commands.csv
    """
    parser = ui.ArgumentParser(description="Commands that make the fitted arm follow a path, correcting for delay, friction, the firmware "
                                           "ramp and the torque limit. Designed and scored in simulation only: a real arm gains less.",
                               quiet=True, julia=True,
                               epilog="examples:\n"
                                      "  actuatorid compensate path.csv --values my_arm.toml --out commands.csv\n"
                                      "  actuatorid compensate path.csv --values library:sts3215-follower --margin 0.1")
    parser.add_argument("path", help="CSV with t and command_<joint> columns, rad (a log of actuatorid calibrate --record will do)")
    parser.add_argument("--values", required=True, help="fitted values: actuatorid calibrate's my_arm.toml, or library:<name>")
    parser.add_argument("--arm", default=None, help="description of the links: a file, or so101, so100, lekiwi, koch (default: so101)")
    parser.add_argument("--out", default="commands.csv", help="where to write the commands (default: commands.csv)")
    tuning = parser.add_argument_group("method")
    tuning.add_argument("--margin", type=float, default=0.2, help="commands stay within this much of the path's range per joint, rad (default 0.2)")
    tuning.add_argument("--knot", type=float, default=0.04, help="spacing of the command corrections, s (default 0.04)")
    tuning.add_argument("--smoothness", type=float, default=1e-6, help="weight on how fast the corrections change, s^2 (default 1e-6)")
    tuning.add_argument("--iterations", type=int, default=30, help="Levenberg-Marquardt iterations at most (default 30)")
    args = parser.parse_args(argv)
    if args.margin < 0 or args.knot <= 0 or args.smoothness < 0 or args.iterations < 1:
        parser.error("--margin and --smoothness must not be negative, --knot and --iterations must be positive")

    from . import arms
    from .sim import acceleration_limits, load_values

    try:
        values = load_values(args.values)
    except (OSError, ValueError, KeyError) as problem:
        ui.fail(*ui.problem(problem))
    names = list(values)
    t, path = read_path(args.path, names)
    arm, _ = arms.resolve(args.arm)
    ui.header("actuatorid compensate")
    ui.start_julia()
    from . import core

    with ui.progress(f"compensating {len(t)} samples, {t[-1]:.1f} s"):
        result = core.compensate(arm, list(values.values()), t, path, acceleration=acceleration_limits(args.values), margin=args.margin,
                                 knot=args.knot, smoothness=args.smoothness, iterations=args.iterations)
    write_commands(args.out, t, names, result["commands"])
    print(ui.section("Simulated tracking error"))
    print(report(names, result["raw_rmse"], result["rmse"]))
    print(ui.fields([("commands", args.out), ("iterations", f"{result['iterations']}" + ("" if result["converged"] else ", not converged: try --iterations 60")),
                     ("note", "simulated in the fitted model; on the real arm the gain is smaller")]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
