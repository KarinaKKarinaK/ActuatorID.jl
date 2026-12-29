"""Check a LeRobot dataset or CSV logs for problems a dynamics fit cannot fix, before fitting. Plain Python, no Julia.

    actuatorid-check --hf-dataset user/repo [--episodes 0 1 2 3] [--model so101_new_calib.xml]
    actuatorid-check file-000.parquet
    actuatorid-check log1.csv log2.csv          # columns t, command_<joint>, angle_<joint>, radians

Per joint it reports, from `action` (the command, the leader in teleoperation) and
`observation.state` (where the follower was):

- units: meta/info.json does not record them. A value past 100 proves degrees (normalized data
  stops at 100); none past 3.2 looks like radians; values that pile up at exactly 100 look like
  LeRobot's normalized clamp. Anything else is not provable and needs --units when fitting.
- range gap: how much further the command goes than the follower at either end of the range,
  after the offset below (0.5 and 99.5 percentiles). WARN past 5 deg, FAIL past 10.
- at limit: share of samples where the follower sits still within 1 deg of its own extreme while
  the command is over 3 deg beyond it: a hard stop or a calibration limit. WARN past 2%, FAIL past 10%.
- offset: median of state minus command while both are still (under 3 deg/s), a likely
  calibration offset between leader and follower. Gravity sag gives a degree or two. WARN past 3 deg, FAIL past 10.
- delay: lag of the follower behind the command, from the cross-correlation of their velocities,
  in ms at the logs' frame rate. It holds the servo's response as well as its dead time, so it
  comes out above the delay a fit reports (about 100 ms here where fits give 0 to 50). WARN past 300 ms or with a weak correlation (under 0.3), FAIL
  when the follower leads the command by more than a frame (columns swapped or misaligned).
- calibration: for SO-100/SO-101 degrees data, LeRobot's convention, old (before 0.2, arm stretched out
  = 0, `main_` joint names) or new (zero mid-range), from the names and the ranges (actuatorid.convention).
  With --calibration auto (default) an old dataset is checked mapped to the model's zeros, as
  actuatorid calibrate --hf-dataset fits it.
- motion: seconds the follower moved (over 3 deg/s) and the range it covered, per joint. WARN under
  20 s or 10 deg: too little motion to pin that joint's values, so the fit falls back on its start.
  Thirty seconds of varied moves already fits well (benchmark/results/data_needed.md); `--record` gives two minutes.
- with --model: share of samples past the model's joint range by more than 0.05 rad, as
  actuatorid calibrate --compare notes it. WARN past 5%, FAIL past 50% (the zeros differ).

The gripper is never FAIL: closing on an object holds it short of its command.
Normalized data is read as -100 to 100 over --range-deg (default 200, so about one unit per
degree). Exit code 1 if any item is FAIL, else 0.
"""

import json
import math
from pathlib import Path

import numpy as np

from . import ui
from .convention import RANGES, describe, detect, to_model

HERE = Path(__file__).parent

# thresholds, degrees unless said otherwise: (WARN past, FAIL past)
RANGE_GAP = (5.0, 10.0)
AT_LIMIT = (0.02, 0.10)  # share of samples
OFFSET = (3.0, 10.0)
LATE_MS = 300.0  # WARN past this delay
WEAK = 0.3  # WARN below this velocity correlation
OUTSIDE = (0.05, 0.50)  # share of samples past the model's joint range
MARGIN = 0.05  # rad past the model's joint range before a sample counts
NEAR_EXTREME, BEYOND, STILL_FRAME, STILL = 1.0, 3.0, 0.5, 3.0  # deg, deg, deg per frame, deg/s
MOVED = 2.0  # a command range under this is "barely moves": no delay
MOTION_S, SPAN = 20.0, 10.0  # WARN under: seconds the follower moved, deg it covered (benchmark/results/data_needed.md: 30 s of moves fits well)


def default_names(count):
    """SO-101 joint names for 6 joints, else joint1, joint2, ...

    Example:

        >>> from actuatorid.check import default_names
        >>> default_names(3)
        ['joint1', 'joint2', 'joint3']
    """
    import tomllib

    with open(HERE / "so101_start.toml", "rb") as file:
        names = [j["name"] for j in tomllib.load(file)["joint"]]
    return names if count == len(names) else [f"joint{i + 1}" for i in range(count)]


def info_names(info):
    """Joint names from a LeRobot meta/info.json, read into a dict; raises ValueError if action and observation.state differ.

    Example:

        >>> from actuatorid.check import info_names
        >>> feature = {"names": ["shoulder_pan.pos", "gripper.pos"]}
        >>> info_names({"features": {"action": feature, "observation.state": feature}})
        ['shoulder_pan', 'gripper']
    """
    from .hub import joint_names

    features = info.get("features", {})
    for key in ("action", "observation.state"):
        if key not in features:
            raise ValueError(f"no {key} feature in meta/info.json")
    names = joint_names(features["observation.state"])
    if joint_names(features["action"]) != names:
        raise ValueError(f"action joints {joint_names(features['action'])} are not observation.state's {names}")
    return names


def raw_episodes(path, chosen=None):
    """Episodes of one parquet file as stored: t, commands and angles in the dataset's own units.

    Example:

        from actuatorid.check import raw_episodes

        logs = raw_episodes("file-000.parquet", chosen=[0, 1])
        logs[0]["commands"].shape             # (frames, joints), in the dataset's units
    """
    from .lerobot import episodes

    to_raw = 180 / math.pi  # episodes() with units="degrees" and no range scales every joint, gripper too, by pi/180
    return [{"t": e["t"], "commands": e["commands"] * to_raw, "angles": e["angles"] * to_raw} for e in episodes(path, "degrees", None, chosen)]


def load_parquets(paths):
    """(logs, names, info) from local parquet files; names from a meta/info.json above them when there is one.

    Example:

        from actuatorid.check import load_parquets

        logs, names, info = load_parquets(["data/chunk-000/file-000.parquet"])
    """
    logs = [log for p in paths for log in raw_episodes(p)]
    info = {}
    for parent in Path(paths[0]).resolve().parents:
        if (parent / "meta" / "info.json").is_file():
            info = json.loads((parent / "meta" / "info.json").read_text())
            break
    names = info_names(info) if info else default_names(logs[0]["commands"].shape[1])
    return logs, names, info


def load_hub(repo, chosen=None):
    """(logs, names, info, largest |value| in meta/stats.json or None) of a Hub dataset, episodes `chosen` (default: the first 10).

    Example:

        from actuatorid.check import load_hub

        logs, names, info, largest = load_hub("user/so101_dataset", chosen=[0, 1, 2])
    """
    from .hub import download, episode_files, stats_largest

    root = download(repo, ["meta/*", "meta/**"])
    info = json.loads((root / "meta" / "info.json").read_text())
    names = info_names(info)
    total = info.get("total_episodes", 0)
    chosen = list(chosen) if chosen else list(range(min(10, total)))
    missing = [e for e in chosen if not 0 <= e < total]
    if missing:
        raise ValueError(f"{repo} has episodes 0 to {total - 1}, not {missing}")
    files = episode_files(root, info, chosen)
    root = download(repo, ["meta/*", "meta/**", *files], f"episodes {chosen[0]} to {chosen[-1]}" if len(chosen) > 1 else f"episode {chosen[0]}")
    logs = [log for path, wanted in files.items() for log in raw_episodes(root / path, wanted)]
    return logs, names, info, stats_largest(root)


def load_csvs(paths):
    """(logs, names) from CSVs with columns t, command_<joint> and angle_<joint>, in radians.

    Example:

        from actuatorid.check import load_csvs

        logs, names = load_csvs(["steps.csv", "slow.csv"])
    """
    from .calibrate import read_logs

    with open(paths[0]) as file:
        header = file.readline().strip().split(",")
    names = [c[len("command_"):] for c in header if c.startswith("command_")]
    return read_logs(paths, names), names


def is_gripper(name):
    """Whether a joint name is a gripper, which LeRobot stores as 0 to 100.

    Example:

        >>> from actuatorid.check import is_gripper
        >>> is_gripper("gripper"), is_gripper("elbow_flex")
        (True, False)
    """
    return "gripper" in name.lower()


def infer_units(logs, names, largest=None):
    """(units, proven, why) from the joint values, the gripper left out (0 to 100 in every LeRobot mode).

    Example:

        from actuatorid.check import infer_units

        infer_units(logs, names)
        # ('degrees', False, 'values stay within 60: degrees or normalized, not provable from the data; ...')
    """
    arm = [i for i, n in enumerate(names) if not is_gripper(n)] or list(range(len(names)))
    values = np.abs(np.concatenate([np.concatenate([log["commands"][:, arm], log["angles"][:, arm]]).ravel() for log in logs]))
    top = max(float(values.max()), largest or 0.0)
    if top > 100.5:
        return "degrees", True, f"values reach {top:.0f}, past the 100 that normalized data stops at"
    if top < 3.2:
        return "radians", False, f"no value past {top:.2f}: looks like radians, which LeRobot does not store; actuatorid-calibrate refuses it"
    clamped = float(np.mean(np.isclose(values, 100.0, atol=1e-3)))
    if clamped > 0.001:
        return "normalized", False, f"{100 * clamped:.1f}% of values sit at exactly 100, LeRobot's normalized clamp; likely normalized, not proven"
    return "degrees", False, f"values stay within {top:.0f}: degrees or normalized, not provable from the data; read as degrees, give --units when fitting"


def to_radians(units, names, range_deg=None):
    """Per joint factor from the stored values to radians, as actuatorid.lerobot reads them.

    Example:

        >>> from actuatorid.check import to_radians
        >>> to_radians("degrees", ["shoulder_pan", "elbow_flex"])
        array([0.01745329, 0.01745329])
    """
    count = len(names)
    if units == "radians":
        return np.ones(count)
    ranges = list(range_deg) * count if range_deg and len(range_deg) == 1 else list(range_deg or [])
    if ranges and len(ranges) != count:
        raise ValueError("--range-deg needs one value or one per joint")
    if units == "degrees":  # the gripper is 0 to 100 over its range even with use_degrees
        return np.array([math.radians(ranges[i] if ranges else 100.0) / 100 if is_gripper(n) else math.pi / 180 for i, n in enumerate(names)])
    return np.array([math.radians(ranges[i] if ranges else (100.0 if is_gripper(n) else 200.0)) / (100 if is_gripper(n) else 200)
                     for i, n in enumerate(names)])


def frame_rate(logs):
    """Frames per second of the logs, from the median time step.

    Example:

        >>> import numpy as np
        >>> from actuatorid.check import frame_rate
        >>> round(frame_rate([{"t": np.arange(0, 10, 1 / 30)}]))
        30
    """
    steps = np.concatenate([np.diff(log["t"]) for log in logs if len(log["t"]) > 1])
    return 1.0 / float(np.median(steps))


def delay(logs, i, fps, most=0.5):
    """(lag in frames, peak correlation) of the state's velocity behind the command's, over lags -5 frames to `most` s.

    Example:

        from actuatorid.check import delay

        lag, peak = delay(logs, 0, fps=30.0)  # (3.2, 0.97): the state follows the command 3.2 frames later
    """
    lags = range(-5, max(int(most * fps), 2) + 1)
    sums = np.zeros(len(lags))
    norm_c = norm_s = 0.0
    for log in logs:
        c, s = np.diff(log["commands"][:, i]), np.diff(log["angles"][:, i])
        c, s = c - c.mean() if len(c) else c, s - s.mean() if len(s) else s
        norm_c, norm_s = norm_c + float(c @ c), norm_s + float(s @ s)
        for j, k in enumerate(lags):
            if len(c) > abs(k):
                sums[j] += float(c[: len(c) - k] @ s[k:]) if k >= 0 else float(c[-k:] @ s[: len(s) + k])
    if norm_c == 0 or norm_s == 0:
        return math.nan, 0.0
    corr = sums / math.sqrt(norm_c * norm_s)
    j = int(np.argmax(corr))
    lag = float(lags[j])
    if 0 < j < len(corr) - 1:  # parabola through the peak, for a fraction of a frame
        a, b, c = corr[j - 1], corr[j], corr[j + 1]
        if a - 2 * b + c < 0:
            lag += 0.5 * (a - c) / (a - 2 * b + c)
    return lag, float(corr[j])


def analyze(logs, names, fps):
    """Per joint numbers, from logs in degrees (normalized data: about one unit per degree).

    Example:

        from actuatorid.check import analyze

        rows = analyze(logs, names, fps=30.0)
        rows[0]["name"], rows[0]["gap"], rows[0]["delay_ms"]   # ('shoulder_pan', 0.0, 106.6)
    """
    commands = np.concatenate([log["commands"] for log in logs])
    angles = np.concatenate([log["angles"] for log in logs])
    rows = []
    for i, name in enumerate(names):
        c, s = commands[:, i], angles[:, i]
        frame = np.concatenate([np.r_[0.0, np.abs(np.diff(log["angles"][:, i]))] for log in logs])
        speed_c = np.concatenate([np.abs(np.gradient(log["commands"][:, i], log["t"])) if len(log["t"]) > 1 else np.zeros(len(log["t"])) for log in logs])
        speed_s = np.concatenate([np.abs(np.gradient(log["angles"][:, i], log["t"])) if len(log["t"]) > 1 else np.zeros(len(log["t"])) for log in logs])
        top, bottom = float(s.max()), float(s.min())
        flat = frame < STILL_FRAME
        at_top = flat & (s > top - NEAR_EXTREME) & (c - s > BEYOND)
        at_bottom = flat & (s < bottom + NEAR_EXTREME) & (s - c > BEYOND)
        limited = at_top | at_bottom
        still = (speed_c < STILL) & (speed_s < STILL) & ~limited
        offset = float(np.median(s[still] - c[still])) if still.sum() >= 30 else math.nan
        shift = 0.0 if math.isnan(offset) else offset
        lo_c, hi_c = np.percentile(c, [0.5, 99.5])
        lo_s, hi_s = np.percentile(s, [0.5, 99.5])
        gap_hi, gap_lo = hi_c + shift - hi_s, lo_s - (lo_c + shift)  # positive: the command goes further than the follower
        gap = float(gap_hi if abs(gap_hi) >= abs(gap_lo) else -gap_lo)
        lag, peak = delay(logs, i, fps) if np.ptp(c) >= MOVED else (math.nan, 0.0)
        rows.append({"name": name, "command": (float(c.min()), float(c.max())), "state": (bottom, top), "gap": gap,
                     "gap_end": "top" if abs(gap_hi) >= abs(gap_lo) else "bottom", "at_limit": float(limited.mean()),
                     "offset": offset, "lag": lag, "peak": peak, "delay_ms": 1000 * lag / fps, "outside": None,
                     "moving_s": float(sum(np.sum(np.abs(np.gradient(log["angles"][:, i], log["t"])) > STILL) * np.median(np.diff(log["t"]))
                                           for log in logs if len(log["t"]) > 1)),
                     "span": float(np.percentile(s, 99.5) - np.percentile(s, 0.5))})
    return rows


def outside_model(model_path, names, logs_rad):
    """{joint: share of samples past the model's joint range}; joints not in the model, or without a range, left out.

    Example:

        from actuatorid.check import outside_model

        outside_model("so101_new_calib.xml", names, logs_rad)   # {'shoulder_pan': 0.0, 'elbow_flex': 0.12, ...}
    """
    import mujoco

    from .calibrate import outside_range

    model = mujoco.MjModel.from_xml_path(str(model_path))
    angles = np.concatenate([log["angles"] for log in logs_rad])
    known = [n for n in names if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n) >= 0]
    shares = outside_range(model, known, angles[:, [names.index(n) for n in known]], MARGIN)
    return {n: share for n, share in zip(known, shares) if share is not None}


def grade(value, limits, gripper=False):
    """OK, WARN or FAIL for a value against its (warn, fail) limits; a gripper never fails.

    Example:

        >>> from actuatorid.check import RANGE_GAP, grade
        >>> grade(4.0, RANGE_GAP), grade(12.0, RANGE_GAP), grade(12.0, RANGE_GAP, gripper=True)
        ('OK', 'FAIL', 'WARN')
    """
    status = "FAIL" if value > limits[1] else "WARN" if value > limits[0] else "OK"
    return "WARN" if gripper and status == "FAIL" else status


def verdicts(rows, units, proven, why, fps, model=None):
    """[(item, status, text)] for the whole dataset, worst joint named.

    Example:

        from actuatorid.check import analyze, infer_units, verdicts

        units, proven, why = infer_units(logs, names)
        verdicts(analyze(logs, names, 30.0), units, proven, why, 30.0)
        # [('units', 'WARN', 'degrees: values stay within 60: ...'), ('range gap', 'OK', 'every joint within 5 deg'), ...]
    """
    items = [("units", "OK" if proven else "WARN", f"{units}: {why}")]

    def item(label, key, limits, show, note):
        found = [(grade(abs(r[key]), limits, is_gripper(r["name"])), r) for r in rows if r[key] is not None and not math.isnan(r[key])]
        bad = [(s, r) for s, r in found if s != "OK"]
        status = "FAIL" if any(s == "FAIL" for s, _ in bad) else "WARN" if bad else "OK"
        text = "; ".join(f"{r['name']} {show(r)} ({s})" for s, r in bad) + (f". {note}" if bad else "") if bad else "every joint within " + show_limit(limits, key)
        items.append((label, status, text))

    def show_limit(limits, key):
        return f"{100 * limits[0]:.0f}%" if key in ("at_limit", "outside") else f"{limits[0]:g} deg"

    item("range gap", "gap", RANGE_GAP, lambda r: f"command passes the follower by {abs(r['gap']):.1f} deg at the {r['gap_end']}",
         "Leader and follower ranges differ: a hard stop or a calibration difference, which no actuator model fits")
    item("at limit", "at_limit", AT_LIMIT, lambda r: f"{100 * r['at_limit']:.1f}% of samples",
         "The follower sits at its extreme while the command goes on; the fit sees a servo that stopped answering")
    item("offset", "offset", OFFSET, lambda r: f"{r['offset']:+.1f} deg",
         "A constant offset between leader and follower when still: recalibrate one of them")
    late = [r for r in rows if not math.isnan(r["lag"]) and (r["delay_ms"] > LATE_MS or r["peak"] < WEAK)]
    lead = [r for r in rows if not math.isnan(r["lag"]) and r["lag"] < -1.0]
    text = "; ".join([f"{r['name']} leads the command by {-r['delay_ms']:.0f} ms" for r in lead]
                     + [f"{r['name']} {r['delay_ms']:.0f} ms, correlation {r['peak']:.2f}" for r in late if r not in lead])
    items.append(("delay", "FAIL" if lead else "WARN" if late else "OK",
                  (text + (". The follower should lag the command: check that action and observation.state are not swapped" if lead else ""))
                  if text else f"every moving joint lags 0 to {LATE_MS:g} ms at {fps:.0f} fps, correlation {WEAK:g} or more"))
    weak = [r for r in rows if not is_gripper(r["name"]) and (r["moving_s"] < MOTION_S or r["span"] < SPAN)]
    items.append(("motion", "WARN" if weak else "OK",
                  "; ".join(f"{r['name']} moved {r['moving_s']:.0f} s over {r['span']:.0f} deg" for r in weak)
                  + ". Too little motion to pin these joints: record more varied moves, or use actuatorid calibrate --record"
                  if weak else f"every joint moved {MOTION_S:g} s or more over {SPAN:g} deg or more"))
    if model is not None:
        item("model range", "outside", OUTSIDE, lambda r: f"{100 * r['outside']:.0f}% of samples past {Path(model).name}",
             "The data's zero is probably not the model's (LeRobot before 0.2 calibrated other zeros)")
    return items


def table(rows, model=False):
    """The per joint numbers of `analyze` as an aligned table with a units line, with the model column when `model` is set.

    Example:

        from actuatorid.check import analyze, table

        print(table(analyze(logs, names, 30.0)))
        #   joint         command        state          range gap  at limit  offset  delay
        #                 deg            deg            deg        %         deg     ms
        #   ------------  -------------  -------------  ---------  --------  ------  -----
        #   shoulder_pan  -60.0 to 60.0  -60.0 to 60.0        0.0       0.0             107
    """
    def pair(p):
        return f"{p[0]:.1f} to {p[1]:.1f}"

    body = [[r["name"], pair(r["command"]), pair(r["state"]), f"{r['gap']:.1f}", f"{100 * r['at_limit']:.1f}",
             ui.num(r["offset"], "{:+.1f}"), ui.num(r["delay_ms"], "{:.0f}")] + ([ui.num(r["outside"] and 100 * r["outside"], "{:.1f}")] if model else [])
            for r in rows]
    return ui.table(["joint", "command", "state", "range gap", "at limit", "offset", "delay"] + (["outside model"] if model else []), body,
                    units=["", "deg", "deg", "deg", "%", "deg", "ms"] + (["%"] if model else []))


@ui.command
def main(argv=None):
    """Command line entry point of `actuatorid-check`: check a dataset before fitting, no Julia needed. Run with `--help` for every option.

    Example:

        actuatorid-check --hf-dataset user/so101_dataset
    """
    parser = ui.ArgumentParser(description="Check a LeRobot dataset or CSV logs for problems a dynamics fit cannot fix, before fitting. No Julia needed.",
                               quiet=True, epilog="Exits 1 if an item fails, else 0.\n\nexamples:\n"
                                                  "  actuatorid check --hf-dataset user/repo --episodes 0 1 2 3\n"
                                                  "  actuatorid check file-000.parquet --model so101_new_calib.xml\n"
                                                  "  actuatorid check log1.csv log2.csv log3.csv")
    parser.add_argument("logs", nargs="*", help="LeRobot .parquet files or CSVs (t, command_<joint>, angle_<joint>, radians)")
    data = parser.add_argument_group("data")
    data.add_argument("--hf-dataset", metavar="REPO", default=None, help="a LeRobot dataset on the Hugging Face Hub, such as user/repo; "
                        "needs pip install 'actuatorid[lerobot]'")
    data.add_argument("--episodes", type=int, nargs="+", default=None, help="with --hf-dataset: episodes to check (default: the first 10)")
    data.add_argument("--units", choices=["degrees", "normalized", "radians"], default=None, help="the data's units, if known (default: inferred)")
    data.add_argument("--range-deg", type=float, nargs="+", default=None, help="for normalized data: calibrated range of the joints, "
                        "one value or one per joint (default 200, gripper 100)")
    data.add_argument("--calibration", choices=["auto", "old", "new"], default="auto", help="LeRobot's calibration convention of "
                        "SO-100/SO-101 degrees data: old (before 0.2) is mapped to the model's zeros; auto (default) maps when detected")
    parser.add_argument_group("model").add_argument("--model", default=None, help="MuJoCo model of the arm: also count samples past its joint ranges (needs mujoco)")
    args = parser.parse_args(argv)
    if bool(args.logs) == bool(args.hf_dataset):
        parser.error("give either logs or --hf-dataset REPO")
    largest, info = None, {}
    csv = bool(args.logs) and not any(str(p).endswith(".parquet") for p in args.logs)
    try:
        if args.hf_dataset:
            logs, names, info, largest = load_hub(args.hf_dataset, args.episodes)
        elif all(str(p).endswith(".parquet") for p in args.logs):
            logs, names, info = load_parquets(args.logs)
        elif not any(str(p).endswith(".parquet") for p in args.logs):
            logs, names = load_csvs(args.logs)
        else:
            parser.error("give either parquet files or CSVs, not both")
    except (OSError, ValueError) as problem:
        ui.fail(*ui.problem(problem))
    if not logs:
        parser.error("no episodes found")

    units, proven, why = infer_units(logs, names, largest)
    if csv:
        units, proven, why = "radians", True, "CSV logs are radians by their format"
    elif args.units:
        units, proven, why = args.units, True, f"given with --units (the data alone says: {why})"
    scale = to_radians(units, names, args.range_deg)
    logs_rad = [{"t": log["t"], "commands": log["commands"] * scale, "angles": log["angles"] * scale} for log in logs]
    convention = None
    if not csv and units == "degrees" and set(RANGES) <= set(names):
        found, reason = detect(info, logs_rad, names, units)
        use = args.calibration if args.calibration != "auto" else ("old" if found == "old" else "new")
        convention = describe(found, reason) + ("; shifted to the model's zeros for this check" if use == "old" else "")
        if use == "old":
            logs_rad = to_model(logs_rad, names)
    logs_deg = [{"t": log["t"], "commands": log["commands"] * 180 / math.pi, "angles": log["angles"] * 180 / math.pi} for log in logs_rad]
    fps = frame_rate(logs)
    rows = analyze(logs_deg, names, fps)
    if args.model:
        try:
            shares = outside_model(args.model, names, logs_rad)
        except ImportError:
            parser.error("--model needs MuJoCo: pip install 'actuatorid[mujoco]'")
        except ValueError as problem:
            parser.error(f"--model {args.model}: {problem}")
        for r in rows:
            r["outside"] = shares.get(r["name"])

    source = args.hf_dataset or ", ".join(Path(p).name for p in args.logs)
    stated = f", {info['fps']} fps in meta/info.json" if info.get("fps") else ""
    samples = sum(len(log["t"]) for log in logs)
    print(ui.fields([("source", source), ("robot", info.get("robot_type", "not given")),
                     ("data", f"{len(logs)} episode(s), {samples} samples, {fps:.1f} fps from the timestamps{stated}"),
                     ("units", f"{units}{'' if proven else ' (not proven)'}; values below in degrees"
                      + (" (normalized: about one unit per degree with a 200 deg range)" if units == "normalized" else "")),
                     ("calibration", convention)]))
    print(ui.section("Per joint"))
    print(table(rows, bool(args.model)))
    items = verdicts(rows, units, proven, why, fps, args.model)
    print(ui.section("Findings"))
    print(ui.table(["item", "status", "detail"], [[label, ui.mark(status), text] for label, status, text in items]))
    worst = "FAIL" if any(s == "FAIL" for _, s, _ in items) else "WARN" if any(s == "WARN" for _, s, _ in items) else "OK"
    print("\n" + ui.fields([("verdict", ui.mark(worst) + {"OK": ": nothing found that a fit cannot handle",
                                                           "WARN": ": fit with care, the items above may skew some joints",
                                                           "FAIL": ": fix the items marked fail or leave those joints out before fitting"}[worst])], indent=0))
    return 1 if worst == "FAIL" else 0


if __name__ == "__main__":
    raise SystemExit(main())
