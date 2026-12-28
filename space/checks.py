"""Input checks for the ActuatorID Space, kept apart from app.py so they run without Gradio or Julia.

Each check raises ValueError with a message the page shows as it is.
"""

import re
from pathlib import Path

MAX_EPISODES = 6          # episodes from a Hub dataset, the last kept out
MAX_FILES = 8             # uploaded logs, the last kept out
MAX_FILE_MB = 20          # per uploaded file
MAX_TOTAL_MB = 60         # all uploaded files together
MAX_SAMPLES = 20000       # samples fitted (rows of all logs): a full --record routine (about 18000), about 7 minutes on 2 vCPU
SUFFIXES = (".csv", ".parquet")

# Hugging Face repo ids: user/name, letters, digits, - _ . ; no "--" or "..", no leading or trailing - or .
_PART = r"[A-Za-z0-9](?:[A-Za-z0-9._-]{0,94}[A-Za-z0-9])?"
_REPO = re.compile(rf"^{_PART}/{_PART}$")


def dataset_id(text):
    """The dataset id `text` stripped, or ValueError. A full https://huggingface.co/datasets/ link is accepted too."""
    repo = (text or "").strip()
    repo = re.sub(r"^https?://huggingface\.co/datasets/", "", repo).strip("/")
    if not repo:
        raise ValueError("enter a dataset id such as user/so101_dataset")
    if not _REPO.match(repo) or "--" in repo or ".." in repo:
        raise ValueError(f"{repo[:100]!r} is not a Hugging Face dataset id (user/name: letters, digits, - _ .)")
    return repo


def episodes(text):
    """Episode numbers from text such as "0 1 2 3" or "0,1,2,3": 2 to MAX_EPISODES distinct ones, or ValueError."""
    parts = [p for p in re.split(r"[\s,]+", (text or "").strip()) if p]
    if not parts:
        return [0, 1, 2, 3]
    if not all(p.isdigit() for p in parts):
        raise ValueError("episodes are whole numbers from 0, such as 0 1 2 3")
    chosen = [int(p) for p in parts]
    if len(set(chosen)) != len(chosen):
        raise ValueError("each episode once, please")
    if not 2 <= len(chosen) <= MAX_EPISODES:
        raise ValueError(f"give 2 to {MAX_EPISODES} episodes: the last is kept out to score the fit")
    return chosen


def dataset_info(repo, info, chosen):
    """Check meta/info.json of `repo` before downloading episodes: an SO-100 or SO-101, the episodes exist, and the
    chosen episodes are short enough. Returns the expected samples (frames) of the chosen episodes."""
    robot = str(info.get("robot_type"))
    if not re.match(r"^so[-_]?10[01]([-_].*)?$|^so_(follower|leader)$", robot, re.IGNORECASE):
        raise ValueError(f"{repo}: robot_type {robot!r} is not an SO-100 or SO-101")
    total, frames, fps = int(info.get("total_episodes") or 0), int(info.get("total_frames") or 0), float(info.get("fps") or 0)
    missing = [e for e in chosen if e >= total]
    if missing:
        raise ValueError(f"{repo} has episodes 0 to {total - 1}, not {missing}")
    samples = frames / total * len(chosen) if total > 0 else 0.0
    if samples > MAX_SAMPLES:
        minutes = f", about {samples / fps / 60:.0f} minutes of motion" if fps > 0 else ""
        raise ValueError(f"{len(chosen)} episodes of {repo} are about {samples:.0f} frames{minutes}; this free Space fits up to "
                         f"{MAX_SAMPLES} frames. Choose fewer episodes, or run actuatorid on your own machine")
    return samples


def uploads(paths):
    """Check uploaded log files: 2 to MAX_FILES CSV or parquet files, each under MAX_FILE_MB, all under MAX_TOTAL_MB."""
    paths = [Path(p) for p in paths or []]
    if len(paths) < 2:
        raise ValueError("upload at least two logs: one or more to fit, the last to score the fit")
    if len(paths) > MAX_FILES:
        raise ValueError(f"upload up to {MAX_FILES} logs")
    wrong = [p.name for p in paths if p.suffix.lower() not in SUFFIXES]
    if wrong:
        raise ValueError(f"only .csv (from actuatorid calibrate --record) and LeRobot .parquet files: not {', '.join(wrong)}")
    if len({p.suffix.lower() for p in paths}) > 1:
        raise ValueError("upload either CSV logs or parquet files, not both")
    sizes = [p.stat().st_size for p in paths]
    big = [p.name for p, s in zip(paths, sizes) if s > MAX_FILE_MB * 1e6]
    if big:
        raise ValueError(f"{', '.join(big)}: over {MAX_FILE_MB} MB")
    if sum(sizes) > MAX_TOTAL_MB * 1e6:
        raise ValueError(f"the logs are over {MAX_TOTAL_MB} MB together")
    return paths


def samples_of(paths):
    """Samples (rows) in the logs, ValueError if over MAX_SAMPLES or if a CSV has no t, a parquet no timestamp column."""
    import pandas as pd

    total = 0
    for path in paths:
        csv = path.suffix.lower() == ".csv"
        column = "t" if csv else "timestamp"
        try:
            if csv:
                table = pd.read_csv(path, usecols=[column])
            else:  # a v3 file packs several episodes, each with its own timestamps from 0
                table = pd.read_parquet(path)
                table = table[[c for c in (column, "episode_index") if c in table]]
            groups = table.groupby("episode_index")[column] if "episode_index" in table else [(None, table[column])]
        except (ValueError, KeyError, OSError) as problem:
            raise ValueError(f"{path.name}: no {column} column ({str(problem).splitlines()[0][:120]})") from problem
        total += sum(len(values) for _, values in groups)
    if total > MAX_SAMPLES:
        raise ValueError(f"the logs have {total} samples; this free Space fits up to {MAX_SAMPLES} (about two minutes at 100 Hz). "
                         "Upload fewer logs, or run actuatorid on your own machine")
    return total
