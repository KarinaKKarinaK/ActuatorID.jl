"""Plain-Python checks of benchmark/community_library.py's discovery filter and sanity rejection, no network or
Julia: run with `python python/test_community.py`."""

import importlib.util
import tempfile
from pathlib import Path

spec = importlib.util.spec_from_file_location("community", Path(__file__).resolve().parent.parent / "benchmark" / "community_library.py")
community = importlib.util.module_from_spec(spec)
spec.loader.exec_module(community)
judge, sane = community.judge, community.sane

NAMES = community.NAMES
TAGS = ["license:apache-2.0", "LeRobot"]


def info(names=[f"{n}.pos" for n in NAMES], robot="so101_follower", fps=30, episodes=10):
    feature = {"dtype": "float32", "shape": [6], "names": names}
    return {"robot_type": robot, "fps": fps, "total_episodes": episodes, "features": {"action": feature, "observation.state": feature}}


def stats(top):
    return {"action": {"min": [-top] * 6, "max": [top] * 6}, "observation.state": {"min": [-top] * 6, "max": [top] * 6}}


def test_judge():
    assert judge("a/b", TAGS, info(), stats(150.0)) == ("degrees", "degrees (stats reach 150)")
    assert judge("a/b", ["license:mit"], info([f"main_{n}" for n in NAMES], "so100"), stats(95.0))[0] == "degrees"
    assert judge("a/b", ["license:cc-by-4.0"], info([f"main_{n}" for n in NAMES], "so100"), None)[0] == "degrees"
    assert judge("a/b", TAGS, info(), stats(95.0)) == (None, "normalized")
    assert judge("a/b", TAGS, info(), stats(1.6)) == (None, "radians")
    assert judge("a/b", TAGS, info(), None) == (None, "units unknown (no meta/stats.json)")
    assert judge("a/b", ["license:cc-by-nc-4.0"], info(), stats(150.0)) == (None, "license cc-by-nc-4.0")
    assert judge("a/b", ["LeRobot"], info(), stats(150.0)) == (None, "license None")
    assert judge("a/so101_sim_cube", TAGS, info(), stats(150.0)) == (None, "simulated")
    assert judge("a/so101_isaaclab_pick", TAGS, info(), stats(150.0)) == (None, "simulated")
    assert judge("a/vla-mujoco-so101-stack", TAGS, info(), stats(150.0)) == (None, "simulated")
    assert judge("a/simple_grab", TAGS, info(), stats(150.0))[0] == "degrees"
    assert judge("a/b", TAGS, None, None) == (None, "no meta/info.json")
    assert judge("a/b", TAGS, info(robot="koch"), stats(150.0)) == (None, "robot_type")
    assert judge("a/b", TAGS, info(names=[f"left_{n}" for n in NAMES] + [f"right_{n}" for n in NAMES]), stats(150.0)) == (None, "joints")
    assert judge("a/b", TAGS, info(fps=15), stats(150.0)) == (None, "fps 15")
    assert judge("a/b", TAGS, info(episodes=3), stats(150.0)) == (None, "episodes 3")


def test_sane():
    own = {"a": 20.0, "b": 25.0, "c": 30.0, "broken": 400.0}
    rejected = sane(own)
    assert list(rejected) == ["broken"] and "400.0" in rejected["broken"] and "25.0" in rejected["broken"]
    assert sane({"a": 20.0, "b": 65.0, "c": 25.0}) == {}  # 65 < 3 x 22.5
    assert list(sane({"a": 20.0, "b": float("nan"), "c": 25.0})) == ["b"]
    assert sane({"a": 20.0}) == {}


def test_list():
    with tempfile.TemporaryDirectory() as folder:
        path = Path(folder) / "list.txt"
        path.write_text("# comment\nx/y degrees\nz/w guessed  # note\n")
        community.append_list({"n/a": ("degrees", ""), "n/b": ("rejected", "fit failed")}, path)
        assert community.read_list(path) == {"x/y": "degrees", "z/w": "guessed", "n/a": "degrees", "n/b": "rejected"}
        assert path.read_text().endswith("n/b rejected  # fit failed\n")
    seed = community.read_list()
    assert len(seed) >= 17 and set(seed.values()) <= set(community.KINDS) | {"rejected"}
    assert community.calibration(community.KINDS["old"]) == "old" and community.calibration(community.KINDS["new"]) == "new"
    assert community.calibration(community.DEGREES) == "auto" and community.calibration(community.GUESSED) == "new"


if __name__ == "__main__":
    test_judge()
    test_sane()
    test_list()
    print("community tests passed")
