"""Logs from a public LeRobot dataset on the Hugging Face Hub, for SO-100, SO-101 and Koch arms.

    actuatorid-calibrate --hf-dataset user/repo --units degrees --out my_arm
    actuatorid-calibrate --hf-dataset user/koch_repo --servos dynamixel --units degrees --out my_koch

A Koch dataset has LeRobot's SO-101 joint names (shoulder_pan to gripper); they are read in that order
as the joints of koch.toml (base_rotation to gripper).

Only meta/ and the data files of the chosen episodes are downloaded (no videos), into the
Hugging Face cache. Both layouts are read: v2.x (one parquet per episode) and v3 (episodes
packed into data/chunk-000/file-000.parquet and so on, found through meta/episodes/).

Units: meta/info.json says nothing about them, so they are asked for. Joint names
`main_shoulder_pan` come from LeRobot before 0.2, which stored degrees; names
`shoulder_pan.pos` from LeRobot 0.2 and later, which stores -100 to 100 over each joint's
calibrated range unless the robot was set to `use_degrees`. Values past 100 in
meta/stats.json rule out normalized data; no value past 3.2 looks like radians, which neither
unit covers, and is refused.
"""

import fnmatch
import json
import os
import re
import time
from pathlib import Path

from . import ui

ROBOT_TYPE = re.compile(r"^so[-_]?10[01]([-_].*)?$|^so_(follower|leader)$", re.IGNORECASE)
KOCH_TYPE = re.compile(r"^koch([-_](follower|v1[-_.]?1))?$", re.IGNORECASE)
LEROBOT_NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
KOCH_NAMES = ["base_rotation", "pitch", "elbow", "wrist_pitch", "wrist_roll", "gripper"]  # koch.toml


def size(count):
    """A byte count as shown: size(1234567) == "1.2 MB"."""
    for unit in ("B", "kB", "MB"):
        if count < 1000:
            return f"{count:.0f} {unit}" if unit == "B" else f"{count:.1f} {unit}"
        count /= 1000
    return f"{count:.1f} GB"


def download(repo, patterns, what="metadata"):
    """Local folder of the dataset `repo` with the files matching `patterns`, through the Hugging Face cache.

    Hugging Face's progress bars are off and its other output goes to ~/.cache/actuatorid/download.log; one line on
    stderr says what came down: "downloading user/repo metadata   done 24 files, 1.2 MB, 0.8 s", or "using cached copy".
    """
    os.environ.setdefault("HF_HUB_DISABLE_PROGRESS_BARS", "1")
    from huggingface_hub import snapshot_download
    from huggingface_hub.utils import disable_progress_bars

    disable_progress_bars()
    began, log = time.time(), ui.cache_dir() / "download.log"
    with ui.progress(f"downloading {repo} {what}") as step:
        try:
            with ui.quiet_output(log):
                root = Path(snapshot_download(repo, repo_type="dataset", allow_patterns=patterns))
        except Exception as error:
            raise ui.UserError(f"could not download {repo}: {str(error).strip().splitlines()[0] if str(error).strip() else type(error).__name__}",
                               f"check the name on https://huggingface.co/datasets/{repo} and the connection; details in {log}") from error
        files = [p for p in root.rglob("*") if p.is_file() and any(fnmatch.fnmatch(p.relative_to(root).as_posix(), x) for x in patterns)]
        new = [p for p in files if p.stat().st_mtime >= began - 1]
        if new:
            step.detail = f"{len(new)} file{'s' * (len(new) != 1)}, {size(sum(p.stat().st_size for p in new))}"
        else:
            step.done = "using cached copy"
    return root


def joint_names(feature):
    """The joint names of a feature, without LeRobot's `main_` prefix and `.pos` ending."""
    names = feature.get("names")
    if isinstance(names, dict):  # {"motors": [...]} in some v2.0 datasets
        names = next(iter(names.values()), None)
    return [re.sub(r"^main_|\.pos$", "", str(n)) for n in names or []]


def check_info(repo, info, names):
    """Raise ValueError unless the dataset is a single SO-100 or SO-101 with position commands for `names`, or a single
    Koch for `names` KOCH_NAMES (its joints then have LeRobot's names)."""
    robot = str(info.get("robot_type"))
    if names == KOCH_NAMES:
        if not KOCH_TYPE.match(robot):
            raise ValueError(f"{repo}: robot_type {robot!r} is not a Koch")
        names = LEROBOT_NAMES
    elif not ROBOT_TYPE.match(robot) or "koch" in robot.lower():
        raise ValueError(f"{repo}: robot_type {robot!r} is not an SO-100 or SO-101")
    features = info.get("features", {})
    for key in ("action", "observation.state"):
        if key not in features:
            raise ValueError(f"{repo}: no {key} feature")
        found = joint_names(features[key])
        if found != names:
            raise ValueError(f"{repo}: {key} joints are {found}, not {names}")


def stats_largest(root):
    """Largest |value| of action and observation.state in meta/stats.json, or None without one (v2.1)."""
    path = root / "meta" / "stats.json"
    if not path.is_file():
        return None
    stats = json.loads(path.read_text())
    return max(abs(v) for key in ("action", "observation.state") for kind in ("min", "max") for v in stats.get(key, {}).get(kind, [0]))


def check_units(repo, largest, units):
    """Raise ValueError if the joint values look like radians (none past 3.2), or are normalized but go past 100."""
    if largest is None:
        return
    if largest < 3.2:
        raise ValueError(f"{repo}: no joint value past {largest:.2f}, which looks like radians; --units takes degrees or normalized "
                         "(-100 to 100) only, so fitting this dataset would give values in the wrong units")
    if units == "normalized" and largest > 100.5:
        raise ValueError(f"{repo}: values reach {largest:.0f}, past the -100 to 100 of normalized data; use --units degrees")


def episode_files(root, info, chosen):
    """{data file: episodes in it} for the episodes `chosen`, from the v2.x path pattern or v3's meta/episodes."""
    pattern = info["data_path"]
    files = {}
    if "{episode_index" in pattern:  # v2.x
        for episode in chosen:
            path = pattern.format(episode_chunk=episode // info.get("chunks_size", 1000), episode_index=episode)
            files.setdefault(path, []).append(episode)
        return files
    import pandas as pd

    table = pd.concat(pd.read_parquet(p, columns=["episode_index", "data/chunk_index", "data/file_index"])
                      for p in sorted((root / "meta" / "episodes").rglob("*.parquet")))
    where = table.set_index("episode_index")
    for episode in chosen:
        if episode not in where.index:
            raise ValueError(f"no episode {episode} in meta/episodes")
        row = where.loc[episode]
        path = pattern.format(chunk_index=int(row["data/chunk_index"]), file_index=int(row["data/file_index"]))
        files.setdefault(path, []).append(episode)
    return files


def logs(repo, names, units, range_deg=None, chosen=None, calibration="new", found=None):
    """Logs for `fit_arm` from the episodes `chosen` (default: the first four) of the Hub dataset `repo`, in that order.
    `calibration` auto or old moves LeRobot before 0.2's joint zeros to the model's (see actuatorid.convention).
    `units` "auto" reads them from the data as actuatorid-check does; `found`, a dict, then gets units, why and proven."""
    from .lerobot import episodes

    root = download(repo, ["meta/*", "meta/**"])
    info = json.loads((root / "meta" / "info.json").read_text())
    check_info(repo, info, names)
    if units != "auto":
        check_units(repo, stats_largest(root), units)
    total = info.get("total_episodes", 0)
    chosen = list(chosen) if chosen else list(range(min(4, total)))
    missing = [e for e in chosen if not 0 <= e < total]
    if missing:
        raise ValueError(f"{repo} has episodes 0 to {total - 1}, not {missing}")
    files = episode_files(root, info, chosen)
    root = download(repo, ["meta/*", "meta/**", *files], f"episodes {', '.join(map(str, chosen))}")
    if units == "auto":
        from .check import infer_units, raw_episodes

        raw = [log for path, wanted in files.items() for log in raw_episodes(root / path, wanted)]
        units, proven, why = infer_units(raw, names, stats_largest(root))
        if units == "normalized" and not range_deg:
            raise ui.UserError(f"{repo}: the joint values look normalized (-100 to 100): {why}",
                               "give --range-deg (the calibrated range of the joints) or --units degrees if they are degrees")
        if found is not None:
            found.update(units=units, why=why, proven=proven)
        check_units(repo, stats_largest(root), units)
    if stats_largest(root) is None:  # no meta/stats.json: look at the episodes read
        import numpy as np
        import pandas as pd

        tables = [pd.read_parquet(root / path, columns=["action", "observation.state"]) for path in files]
        check_units(repo, max(float(np.abs(np.stack(t[k].to_numpy())).max()) for t in tables for k in t), units)
    found = {}
    for path, wanted in files.items():
        for episode, log in zip(wanted, episodes(root / path, units, range_deg, wanted)):
            found[episode] = log
    ui.info(ui.labelled("dataset", f"{repo}: {info.get('robot_type')} at {info.get('fps')} fps, episodes {', '.join(map(str, chosen))} "
                                   f"(the last kept out to score the fit), {units}"))
    out = [found[e] for e in chosen]
    if calibration != "new":
        from .convention import apply

        out, _ = apply(info, out, names, calibration, units, repo)
    return out
