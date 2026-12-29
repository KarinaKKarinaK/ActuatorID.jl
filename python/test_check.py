"""Plain-Python checks of actuatorid-check on synthetic logs, no network or Julia: run with `python python/test_check.py`."""

import contextlib
import io
import json
import math
import re
import tempfile
from pathlib import Path

import numpy as np
import pandas as pd

from actuatorid import check, hub

FPS = 30
NAMES = ["shoulder_lift", "wrist_flex", "gripper"]


def command(seed, seconds=60):
    """Degrees: moves of 2 s at a random speed, each followed by a 1 s hold, within -60 to 60."""
    rng = np.random.default_rng(seed)
    speed = np.concatenate([np.r_[np.full(2 * FPS, v), np.zeros(FPS)] for v in rng.uniform(-30, 30, seconds // 3)])
    angle = np.cumsum(speed) / FPS
    return 60 * np.sin(angle / 60)  # stays within -60 to 60, holds stay holds


def follow(cmd, lag=3, offset=0.0, top=None):
    """The follower: `lag` frames behind (negative: ahead), shifted by `offset`, stopped at `top`."""
    state = np.r_[np.full(lag, cmd[0]), cmd[:-lag]] if lag > 0 else np.r_[cmd[-lag:], np.full(-lag, cmd[-1])] if lag < 0 else cmd.copy()
    state = state + offset
    return np.minimum(state, top) if top is not None else state


def write_csv(folder, name, columns):
    """A CSV log in radians, from {joint: (command, state)} in degrees."""
    n = len(next(iter(columns.values()))[0])
    table = {"t": np.arange(n) / FPS}
    for joint, (c, s) in columns.items():
        table[f"command_{joint}"], table[f"angle_{joint}"] = np.radians(c), np.radians(s)
    path = Path(folder) / f"{name}.csv"
    pd.DataFrame(table).to_csv(path, index=False)
    return str(path)


def run(args):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        code = check.main(args)
    return code, out.getvalue()


def status(text, item):
    """The status of a Findings row, upper case: "  range gap    fail  wrist_flex ..." gives "FAIL"."""
    return next(m.group(1).upper() for m in re.finditer(rf"^  {item}  +(ok|warn|fail)  ", text, re.M))


def detail(text, item):
    return next(m.group(1) for m in re.finditer(rf"^  {item}  +(?:ok|warn|fail)  +(.*)$", text, re.M))


def logs_for(folder, **joint_kwargs):
    """Two CSV logs; joint_kwargs[joint] are follow()'s arguments for that joint."""
    paths = []
    for seed in (1, 2):
        columns = {}
        for i, joint in enumerate(NAMES):
            c = command(10 * seed + i)
            if joint == "gripper":
                c = 30 + c / 2
            columns[joint] = (c, follow(c, **joint_kwargs.get(joint, {})))
        paths.append(write_csv(folder, f"log{seed}", columns))
    return paths


def test_clean():
    with tempfile.TemporaryDirectory() as folder:
        paths = logs_for(folder)
        code, text = run(paths)
        assert code == 0, text
        for item in ("units", "range gap", "at limit", "offset", "delay"):
            assert status(text, item) == "OK", (item, text)
        logs, names = check.load_csvs(paths)
        assert names == NAMES
        degrees = [{"t": log["t"], "commands": np.degrees(log["commands"]), "angles": np.degrees(log["angles"])} for log in logs]
        for row in check.analyze(degrees, names, FPS):
            assert abs(row["delay_ms"] - 100) < 10, row  # 3 frames at 30 fps
            assert abs(row["offset"]) < 0.1 and row["at_limit"] == 0, row


def test_range_gap_and_limit():
    with tempfile.TemporaryDirectory() as folder:  # the follower stops at 40 deg while the command goes to 60, as maeste's wrist_flex
        code, text = run(logs_for(folder, wrist_flex={"top": 40.0}))
        assert code == 1, text
        assert status(text, "range gap") == "FAIL" and "wrist_flex command passes the follower" in text, text
        assert status(text, "at limit") == "FAIL" and "shoulder_lift" not in detail(text, "at limit"), text
        assert "verdict  fail: " in text


def test_offset():
    with tempfile.TemporaryDirectory() as folder:
        code, text = run(logs_for(folder, shoulder_lift={"offset": 5.0}))
        assert code == 0 and status(text, "offset") == "WARN" and "shoulder_lift +5.0 deg" in text, text
        assert status(text, "range gap") == "OK", text  # the offset is taken out of the range gap
    with tempfile.TemporaryDirectory() as folder:
        code, text = run(logs_for(folder, shoulder_lift={"offset": -12.0}))
        assert code == 1 and status(text, "offset") == "FAIL" and "shoulder_lift -12.0 deg" in text, text


def test_gripper_never_fails():
    with tempfile.TemporaryDirectory() as folder:  # closing on an object: held at 25 while the command goes to 60
        code, text = run(logs_for(folder, gripper={"top": 25.0}))
        assert code == 0 and status(text, "range gap") == "WARN" and status(text, "at limit") == "WARN", text


def test_delay():
    with tempfile.TemporaryDirectory() as folder:  # state ahead of the command: columns swapped or misaligned
        code, text = run(logs_for(folder, wrist_flex={"lag": -3}))
        assert code == 1 and status(text, "delay") == "FAIL" and "wrist_flex leads the command by" in text, text
    with tempfile.TemporaryDirectory() as folder:
        code, text = run(logs_for(folder, wrist_flex={"lag": 12}))  # 400 ms
        assert code == 0 and status(text, "delay") == "WARN" and "wrist_flex 400 ms" in text, text


def test_units():
    def logs(values):
        values = np.asarray(values, dtype=float)[:, None].repeat(2, 1)
        return [{"t": np.arange(len(values)), "commands": values, "angles": values}]

    assert check.infer_units(logs([-20, 140]), ["a", "gripper"])[:2] == ("degrees", True)
    assert check.infer_units(logs([-1.2, 2.5]), ["a", "gripper"])[:2] == ("radians", False)
    assert check.infer_units(logs([-100, 100, 100, 30, 100]), ["a", "gripper"])[:2] == ("normalized", False)
    assert check.infer_units(logs([-60.3, 80.1]), ["a", "gripper"])[:2] == ("degrees", False)
    assert check.infer_units(logs([-60.3, 80.1]), ["a", "gripper"], largest=130.0)[:2] == ("degrees", True)  # meta/stats.json
    # the gripper is 0 to 100 in every mode, so it proves nothing
    gripper = [{"t": np.arange(2), "commands": np.array([[10.0, 0], [20.0, 100]]), "angles": np.array([[10.0, 0], [20.0, 100]])}]
    assert check.infer_units(gripper, ["a", "gripper"])[0] == "degrees" and not check.infer_units(gripper, ["a", "gripper"])[1]
    scale = check.to_radians("normalized", ["a", "gripper"], [180, 90])
    assert np.allclose(scale, [math.radians(180) / 200, math.radians(90) / 100])


MODEL = """<mujoco><compiler angle="radian"/><worldbody><body><joint name="shoulder_lift" type="hinge" range="-1.5 1.5"/><geom size="0.1"/>
<body><joint name="wrist_flex" type="hinge" range="-0.3 0.3"/><geom size="0.1"/></body></body></worldbody></mujoco>"""


def test_model_range():
    try:
        import mujoco  # noqa: F401
    except ImportError:
        print("skipped test_model_range: no mujoco")
        return
    with tempfile.TemporaryDirectory() as folder:
        model = Path(folder) / "arm.xml"
        model.write_text(MODEL)
        code, text = run(logs_for(folder) + ["--model", str(model)])
        assert code == 1 and status(text, "model range") == "FAIL" and "wrist_flex" in detail(text, "model range"), text
        assert "shoulder_lift" not in detail(text, "model range"), text  # within -1.5 to 1.5 rad
        assert re.search(r"^  gripper  ", text, re.M)  # not in the model: left blank


def lerobot_dataset(root, top=95.0):
    """A v2.1 LeRobot dataset in degrees, wrist_flex stopped at 40 on the follower while the command goes to 60."""
    names = ["shoulder_pan.pos", "shoulder_lift.pos", "elbow_flex.pos", "wrist_flex.pos", "wrist_roll.pos", "gripper.pos"]
    feature = {"dtype": "float32", "shape": [6], "names": names}
    info = {"codebase_version": "v2.1", "robot_type": "so101_follower", "fps": FPS, "total_episodes": 2, "chunks_size": 1000,
            "data_path": "data/chunk-{episode_chunk:03d}/episode_{episode_index:06d}.parquet", "features": {"action": feature, "observation.state": feature}}
    (root / "meta").mkdir(parents=True)
    (root / "meta" / "info.json").write_text(json.dumps(info))
    (root / "meta" / "stats.json").write_text(json.dumps({"action": {"min": [-top] * 6, "max": [top] * 6}}))
    (root / "data" / "chunk-000").mkdir(parents=True)
    for e in range(2):
        cmd = np.column_stack([command(6 * e + i) for i in range(6)])
        cmd[:, 3] = -command(11)  # 0 to 60
        cmd[:, 5] = 30 + cmd[:, 5] / 2
        state = np.column_stack([follow(cmd[:, i], top=40.0 if i == 3 else None) for i in range(6)])
        pd.DataFrame({"action": list(cmd.astype("float32")), "observation.state": list(state.astype("float32")),
                      "timestamp": np.arange(len(cmd)) / FPS, "episode_index": e}).to_parquet(root / "data" / "chunk-000" / f"episode_{e:06d}.parquet")


def test_parquet_and_hub():
    with tempfile.TemporaryDirectory() as folder:
        root = Path(folder) / "ds"
        lerobot_dataset(root, top=95.0)
        code, text = run([str(root / "data" / "chunk-000" / "episode_000000.parquet")])
        assert code == 1 and re.search(r"^  wrist_flex  ", text, re.M) and "wrist_flex command passes the follower" in text, text
        assert status(text, "units") == "WARN" and "not provable" in text, text  # stays within 60: not provable
        download = hub.download
        hub.download = lambda repo, patterns, what=None: root
        try:
            code, text = run(["--hf-dataset", "user/repo"])
            assert code == 1 and "2 episode(s)" in text and "30 fps in meta/info.json" in text, text
            (root / "meta" / "stats.json").write_text(json.dumps({"action": {"min": [-120] * 6, "max": [120] * 6}}))
            code, text = run(["--hf-dataset", "user/repo", "--episodes", "1"])
            assert status(text, "units") == "OK" and "1 episode(s)" in text, text  # past 100 in meta/stats.json: degrees
        finally:
            hub.download = download


def test_motion():
    with tempfile.TemporaryDirectory() as folder:  # wrist_flex barely moves, the others move for two minutes in all
        paths = []
        for seed in (1, 2):
            columns = {joint: (command(10 * seed + i), follow(command(10 * seed + i))) for i, joint in enumerate(NAMES)}
            still = 20 + command(10 * seed + 1) / 20  # within 3 deg, mostly slow
            columns["wrist_flex"] = (still, follow(still))
            paths.append(write_csv(folder, f"log{seed}", columns))
        code, text = run(paths)
        assert code == 0 and status(text, "motion") == "WARN", text
        assert "wrist_flex moved" in detail(text, "motion") and "shoulder_lift" not in detail(text, "motion"), text
    with tempfile.TemporaryDirectory() as folder:
        code, text = run(logs_for(folder))
        assert status(text, "motion") == "OK", text


if __name__ == "__main__":
    for name, test in list(globals().items()):
        if name.startswith("test_"):
            test()
            print(f"ok {name}")
