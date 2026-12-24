"""Has the arm drifted from a values file fitted earlier? Plain Python, no Julia.

    from actuatorid import drift
    rows = drift.compare(result["joints"], load_values("my_arm.toml"))   # today's fit against last week's file
    print(drift.table(rows))

A change counts as drift only when it is larger than `k` standard errors of today's fit, so a
short log, whose error bars are wide, flags less, and also large enough to matter (`relative`,
`delay`): one fit's error bars are narrow, and alone they flagged unchanged delays in simulation. The earlier file carries no error bars of its
own, so a value it got wrong shows up as drift too, unless it is a passport file
(`actuatorid-passport`), which keeps the error bars of its fit: then the band is both fits'
errors combined, as in ActuatorID.jl's `drift`.

From the command line, against an earlier values or passport file:

    actuatorid-drift last_month_passport.toml today_passport.toml      # two files, no fitting
    actuatorid-drift last_month_passport.toml --logs a.csv b.csv c.csv d.csv --out today   # fits the logs first

It prints a table of every value (before, after, change, verdict), then one line per value that drifted, and
exits 1 if any did, 0 if none did.
"""

import math

from . import ui

KEYS = ("kp", "kv", "damping", "friction", "limit", "delay", "armature", "acceleration")


def compare(joints, reference, k=2.0, relative=0.15, delay=0.003):
    """One row per joint and value both sides have: (joint, key, fitted, reference, change %, stderr, drifted).

    `joints` is `fit_arm(...)["joints"]`, `reference` {joint: {key: value}} as `sim.load_values`
    returns it. Change % is None when the reference is 0 (below 1e-9) or either side is not finite. Drifted is
    True or False when today's standard error is finite, None when it is not (no error bar, as for
    the acceleration limit, or a value the log does not pin down). A flag also needs a change above
    `relative` of the reference value, or above `delay` seconds for the delay (3 physics steps of 1 ms).
    A reference joint with a "stderr" table (a passport file) widens the band: the two errors are combined, as in
    ActuatorID.jl's `drift`.

    Example:

        >>> from actuatorid.drift import compare
        >>> today = [{"name": "elbow_flex", "values": {"kp": 20.0}, "stderr": {"kp": 0.5}}]
        >>> compare(today, {"elbow_flex": {"kp": 16.0}})[0][4:]
        (25.0, 0.5, True)
        >>> compare(today, {"elbow_flex": {"kp": 16.0, "stderr": {"kp": 2.0}}})[0][6]   # 4 within 2 x 2.06
        False
    """
    rows = []
    for joint in joints:
        theirs = reference.get(joint["name"])
        if theirs is None:
            continue
        for key in KEYS:
            if key not in joint["values"] or key not in theirs:
                continue
            fitted, ref = float(joint["values"][key]), float(theirs[key])
            error = float(joint.get("stderr", {}).get(key, math.nan))
            error = math.hypot(error, float(theirs.get("stderr", {}).get(key, 0.0)))  # a passport file keeps its own
            finite = math.isfinite(fitted) and math.isfinite(ref)
            change = 100 * (fitted - ref) / abs(ref) if finite and abs(ref) > 1e-9 else None  # fits leave unused values near 0
            matters = abs(fitted - ref) > (delay if key == "delay" else relative * abs(ref))
            drifted = abs(fitted - ref) > k * error and matters if finite and math.isfinite(error) else None
            rows.append((joint["name"], key, fitted, ref, change, error, drifted))
    return rows


UNITS = {"kp": "N m/rad", "kv": "N m s/rad", "damping": "N m s/rad", "friction": "N m", "limit": "N m", "delay": "ms",
         "armature": "kg m^2", "acceleration": "rad/s^2"}


def _show(key, value):
    # delays in ms with one decimal; a fitted 1e-12 is a value at its bound: show 0
    if key == "delay":
        return f"{1000 * value:.1f}"
    return "0" if abs(value) < 1e-9 else f"{value:.4g}"


def table(rows, k=2.0):
    """`compare`'s rows as an aligned table (value, unit, before, after, change, verdict) and a closing line.
    The verdict is drift, ok, or n/a for a value without a finite error bar, which is not judged.

    Example:

        >>> from actuatorid.drift import table
        >>> print(table([("elbow_flex", "kp", 18.5, 16.0, 15.6, 0.3, True), ("elbow_flex", "delay", 0.021, 0.020, 5.0, 0.001, False)]))
          joint       value  unit     before  after  change  verdict
          ----------  -----  -------  ------  -----  ------  -------
          elbow_flex  kp     N m/rad      16   18.5    +16%  drift
          elbow_flex  delay  ms         20.0   21.0     +5%  ok
        <BLANKLINE>
        drifted: elbow_flex
    """
    body = []
    for name, key, fitted, ref, change, error, drifted in rows:
        verdict = "n/a" if drifted is None else ("drift" if drifted else "ok")
        body.append([name, key, UNITS.get(key, ""), _show(key, ref), _show(key, fitted), "" if change is None else f"{change:+.0f}%", ui.mark(verdict)])
    flagged = sorted({row[0] for row in rows if row[6]})
    end = f"drifted: {', '.join(flagged)}" if flagged else "no drift: no value moved beyond both its error bar and 15% (3 ms for the delay)"
    return ui.table(["joint", "value", "unit", "before", "after", "change", "verdict"], body) + "\n\n" + end


def load(path):
    """An earlier values or passport file: ({joint: values}, the day it was fitted). The day is the passport's date,
    else the file's last change.

    Example:

        from actuatorid.drift import load

        values, day = load("my_arm_passport.toml")
        day                                       # "2026-12-15"
    """
    import tomllib
    from datetime import date
    from pathlib import Path

    from .sim import load_values

    values = load_values(str(path))
    with open(path, "rb") as file:
        day = tomllib.load(file).get("metadata", {}).get("date")
    return values, str(day or date.fromtimestamp(Path(path).stat().st_mtime))


def as_joints(values):
    """A values or passport file, as `load_values` reads it, in the shape of `fit_arm(...)["joints"]` (with the passport's
    standard errors, if any), for `compare`.

    Example:

        >>> from actuatorid.drift import as_joints
        >>> as_joints({"elbow_flex": {"name": "elbow_flex", "kp": 15.0, "heldout_mrad": 9.0, "stderr": {"kp": 0.4}}})
        [{'name': 'elbow_flex', 'values': {'kp': 15.0}, 'stderr': {'kp': 0.4}}]
    """
    return [{"name": name, "values": {k: v[k] for k in KEYS if k in v}, "stderr": dict(v.get("stderr", {}))} for name, v in values.items()]


def lines(rows, day, k=3.0):
    """`compare`'s rows as plain sentences: one per value that drifted, then a line on the rest.

    Example:

        >>> from actuatorid.drift import lines
        >>> rows = [("elbow_flex", "kp", 18.5, 17.0, 8.8, 0.3, True), ("elbow_flex", "delay", 0.021, 0.013, 61.5, 0.001, True),
        ...         ("gripper", "kp", 17.0, 17.0, 0.0, 0.1, False), ("gripper", "acceleration", 40.0, 40.0, 0.0, float("nan"), None)]
        >>> print("\\n".join(lines(rows, "2026-12-15")))
        elbow_flex: kp 9% higher than on 2026-12-15 (18.5, was 17; beyond the 3 sigma band)
        elbow_flex: delay 8.0 ms longer than on 2026-12-15 (21 ms, was 13 ms; beyond the 3 sigma band)
        2 of 3 values with error bars drifted; 1 without error bars not judged
    """
    out = []
    for name, key, fitted, ref, change, error, drifted in rows:
        if not drifted:
            continue
        band = f"beyond the {k:g} sigma band"
        if key == "delay":
            out.append(f"{name}: delay {1000 * abs(fitted - ref):.1f} ms {'longer' if fitted > ref else 'shorter'} than on {day} "
                       f"({1000 * fitted:.0f} ms, was {1000 * ref:.0f} ms; {band})")
        elif change is None:
            out.append(f"{name}: {key} {fitted:.3g}, {ref:.3g} on {day} ({band})")
        else:
            out.append(f"{name}: {key} {abs(change):.0f}% {'higher' if change > 0 else 'lower'} than on {day} ({fitted:.3g}, was {ref:.3g}; {band})")
    judged, flagged = sum(r[6] is not None for r in rows), sum(bool(r[6]) for r in rows)
    rest = f"; {len(rows) - judged} without error bars not judged" if judged < len(rows) else ""
    out.append((f"{flagged} of {judged} values with error bars drifted" if flagged else f"no drift since {day}: {judged} values with error bars compared") + rest)
    return out


@ui.command
def main(argv=None):
    """Command line entry point of `actuatorid-drift`: compare today's fit with an earlier one. Returns 1 if a value drifted,
    0 if none did (2 for a usage error), for scripts. Run with `--help` for every option.

    Example:

        actuatorid-drift my_arm_passport.toml today_passport.toml
        actuatorid-drift my_arm_passport.toml --logs a.csv b.csv c.csv d.csv --out today || echo "recalibrate"
    """
    parser = ui.ArgumentParser(description="Has the arm drifted since an earlier fit? Exits 1 if a value drifted, 0 if none did.", quiet=True, julia=True,
                               epilog="examples:\n"
                                      "  actuatorid drift my_arm_passport.toml today_passport.toml\n"
                                      "  actuatorid drift my_arm.toml --logs a.csv b.csv c.csv d.csv --out today || echo recalibrate\n"
                                      "  actuatorid drift my_arm.toml --hf-dataset user/repo --units degrees --episodes 0 1 2 3")
    parser.add_argument("before", help="the earlier values or passport file (actuatorid-calibrate's my_arm.toml, actuatorid-passport's my_arm_passport.toml)")
    parser.add_argument("after", nargs="?", default=None, help="today's values or passport file; or give --logs or --hf-dataset to fit today's first")
    fit = parser.add_argument_group("fit today's values first")
    fit.add_argument("--logs", nargs="+", default=None, help="today's logs, fitted as actuatorid-calibrate does (the last is kept out)")
    fit.add_argument("--hf-dataset", metavar="REPO", default=None, help="a LeRobot dataset on the Hugging Face Hub (needs --units)")
    fit.add_argument("--units", choices=["degrees", "normalized"], default=None, help="for LeRobot files and --hf-dataset")
    fit.add_argument("--episodes", type=int, nargs="+", default=None, help="with --hf-dataset: episodes to use")
    fit.add_argument("--out", default="today", help="path of the files the fit writes, without the ending (default: today)")
    band = parser.add_argument_group("what counts as drift")
    band.add_argument("--sigmas", type=float, default=3.0, help="drift band, in combined standard errors (default 3)")
    band.add_argument("--relative", type=float, default=0.15, help="smallest change that counts, as a share of the earlier value (default 0.15)")
    band.add_argument("--delay-ms", type=float, default=3.0, help="smallest delay change that counts, ms (default 3)")
    args = parser.parse_args(argv)
    if (args.after is not None) + bool(args.logs) + bool(args.hf_dataset) != 1:
        parser.error("give today's file, --logs or --hf-dataset (one of them)")
    try:
        before, day = load(args.before)
        joints = as_joints(load(args.after)[0]) if args.after else None
    except (OSError, ValueError, KeyError) as problem:
        ui.fail(*ui.problem(problem))
    if joints is None:
        from . import calibrate

        forward = [*(args.logs or []), "--out", args.out, "--no-ranges-per-log"] + (["--quiet"] if args.quiet else []) + (["--verbose"] if args.verbose else [])
        for flag in ("hf_dataset", "units"):
            if getattr(args, flag) is not None:
                forward += ["--" + flag.replace("_", "-"), getattr(args, flag)]
        if args.episodes:
            forward += ["--episodes", *map(str, args.episodes)]
        state = {}
        calibrate.main(forward, keep=state)
        if not state:
            return 2
        joints = state["result"]["joints"]
    rows = compare(joints, before, k=args.sigmas, relative=args.relative, delay=args.delay_ms / 1000)
    text = lines(rows, day, args.sigmas)
    print(ui.section(f"Drift since {day} ({args.sigmas:g} sigma band)"))
    print(table(rows, args.sigmas).rsplit("\n\n", 1)[0])
    print("\n" + "\n".join(text))
    return 1 if any(r[6] for r in rows) else 0



if __name__ == "__main__":
    raise SystemExit(main())
