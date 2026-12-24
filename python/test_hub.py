"""Plain-Python checks of actuatorid.hub on fake datasets, no network or Julia: run with `python python/test_hub.py`."""

import json
import math
import tempfile
from pathlib import Path

import numpy as np
import pandas as pd

from actuatorid import calibrate, hub

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


def frames(episode, start, n=5):
    command = np.full((n, 6), 10.0 * (episode + 1), dtype="float32")
    return pd.DataFrame({"action": list(command), "observation.state": list(command - 1), "timestamp": np.arange(n) / 30 + 0.5,
                         "frame_index": np.arange(n), "episode_index": episode, "index": start + np.arange(n)})


def dataset(root, layout, robot="so101_follower", names=[f"{n}.pos" for n in NAMES], top=95.0):
    feature = {"dtype": "float32", "shape": [6], "names": names}
    info = {"codebase_version": layout, "robot_type": robot, "fps": 30, "total_episodes": 5, "chunks_size": 1000,
            "features": {"action": feature, "observation.state": feature}}
    meta = root / "meta"
    meta.mkdir(parents=True)
    (meta / "stats.json").write_text(json.dumps({"action": {"min": [-top] * 6, "max": [top] * 6}}))
    if layout == "v2.1":
        info["data_path"] = "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet"
        (root / "data" / "chunk-000").mkdir(parents=True)
        for e in range(5):
            frames(e, 5 * e).to_parquet(root / "data" / "chunk-000" / f"episode_{e:06d}.parquet")
    else:  # v3: episodes 0 to 2 in file-000, 3 and 4 in file-001
        info["data_path"] = "data/chunk-{chunk_index:03d}/file-{file_index:03d}.parquet"
        (root / "data" / "chunk-000").mkdir(parents=True)
        (meta / "episodes" / "chunk-000").mkdir(parents=True)
        for f, wanted in enumerate([[0, 1, 2], [3, 4]]):
            pd.concat(frames(e, 5 * e) for e in wanted).to_parquet(root / "data" / "chunk-000" / f"file-{f:03d}.parquet")
        pd.DataFrame({"episode_index": range(5), "data/chunk_index": 0, "data/file_index": [0, 0, 0, 1, 1]}).to_parquet(
            meta / "episodes" / "chunk-000" / "file-000.parquet")
    (meta / "info.json").write_text(json.dumps(info))
    return root


asked = []


def fake(root):
    def download(repo, patterns, what=None):
        asked.append(list(patterns))
        return root
    return download


with tempfile.TemporaryDirectory() as folder:
    for layout in ("v2.1", "v3.0"):
        hub.download = fake(dataset(Path(folder) / layout, layout))
        asked.clear()
        logs = hub.logs("user/repo", NAMES, "degrees", chosen=[4, 1, 3])
        assert len(logs) == 3, layout
        for log, episode in zip(logs, [4, 1, 3]):  # in the order asked, time from zero, degrees to radians
            assert np.isclose(log["t"][0], 0) and np.isclose(log["t"][-1], 4 / 30)
            assert np.isclose(log["commands"][0, 0], math.radians(10 * (episode + 1)))
            assert np.isclose(log["angles"][0, 0], math.radians(10 * (episode + 1) - 1))
        data = sorted(p for p in asked[-1] if p.startswith("data/"))
        expected = {"v2.1": ["data/chunk-000/episode_000001.parquet", "data/chunk-000/episode_000003.parquet", "data/chunk-000/episode_000004.parquet"],
                    "v3.0": ["data/chunk-000/file-000.parquet", "data/chunk-000/file-001.parquet"]}[layout]
        assert data == expected and all(p.startswith("meta") for p in asked[0]), asked  # only meta/, then only the files needed
        assert len(hub.logs("user/repo", NAMES, "normalized", [200])) == 4  # the first four by default
        print(f"{layout}: ok")

    # LeRobot before 0.2 named joints main_shoulder_pan
    hub.download = fake(dataset(Path(folder) / "old", "v2.0", robot="so100", names=[f"main_{n}" for n in NAMES]))
    assert len(hub.logs("user/repo", NAMES, "degrees", chosen=[0, 1])) == 2

    # a Koch dataset has the SO-101 joint names; read as the joints of koch.toml
    hub.download = fake(dataset(Path(folder) / "koch", "v2.0", robot="koch", names=[f"main_{n}" for n in NAMES]))
    assert len(hub.logs("user/repo", hub.KOCH_NAMES, "degrees", chosen=[0, 1])) == 2
    hub.download = fake(dataset(Path(folder) / "so_as_koch", "v2.0", robot="so100", names=[f"main_{n}" for n in NAMES]))
    try:
        hub.logs("user/repo", hub.KOCH_NAMES, "degrees", chosen=[0, 1])
        raise AssertionError("an SO-100 accepted as a Koch")
    except ValueError as error:
        assert "not a Koch" in str(error), error

    for robot, names, top, problem in [("koch", None, 95.0, "not an SO-100"), ("bi_so101_follower", None, 95.0, "not an SO-100"),
                                       ("so101", [f"left_{n}.pos" for n in NAMES], 95.0, "joints are"),
                                       ("so101", None, 170.0, "past the -100 to 100"), ("so101", None, 1.9, "looks like radians")]:
        hub.download = fake(dataset(Path(tempfile.mkdtemp(dir=folder)), "v3.0", robot, names or [f"{n}.pos" for n in NAMES], top))
        try:
            hub.logs("user/repo", NAMES, "normalized", [200])
            raise AssertionError(f"{robot} {names} {top} accepted")
        except ValueError as error:
            assert problem in str(error), error
    # v2.1 has no meta/stats.json: the episodes read are looked at instead
    root = dataset(Path(tempfile.mkdtemp(dir=folder)), "v2.1")
    (root / "meta" / "stats.json").unlink()
    hub.download = fake(root)
    assert len(hub.logs("user/repo", NAMES, "degrees", chosen=[0, 1])) == 2
    for episode in (0, 1):
        path = root / "data" / "chunk-000" / f"episode_{episode:06d}.parquet"
        table = pd.read_parquet(path)
        for key in ("action", "observation.state"):
            table[key] = [row / 100 for row in table[key]]
        table.to_parquet(path)
    try:
        hub.logs("user/repo", NAMES, "degrees", chosen=[0, 1])
        raise AssertionError("radians without stats.json accepted")
    except ValueError as error:
        assert "looks like radians" in str(error), error
    print("refused: other robots, other joints, normalized past 100, radians: ok")

# the units are asked for, not guessed
try:
    calibrate.main(["--hf-dataset", "user/repo", "--out", "x"])
    raise AssertionError("no --units accepted")
except SystemExit as stop:
    assert stop.code == 2
print("--hf-dataset needs --units: ok")
