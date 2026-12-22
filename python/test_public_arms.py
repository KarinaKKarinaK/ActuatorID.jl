"""Plain-Python checks of benchmark/public_arms.py's helpers, no network, MuJoCo or Julia: run with
`python python/test_public_arms.py`."""

import importlib.util
import sys
from pathlib import Path

import numpy as np

path = Path(__file__).resolve().parent.parent / "benchmark" / "public_arms.py"
spec = importlib.util.spec_from_file_location("public_arms", path)
public = importlib.util.module_from_spec(spec)
sys.modules["public_arms"] = public
spec.loader.exec_module(public)


def test_outside():
    names = ["a", "b", "c"]
    angles = np.zeros((100, 3))
    angles[:6, 0] = 2.0  # 6% past: out
    angles[:4, 1] = 2.0  # 4% past: in
    angles[:, 2] = 1.04  # within the 0.05 rad margin: in
    assert public.outside(angles, [-1, -1, -1], [1, 1, 1], [True, True, True], names) == ["a"]
    assert public.outside(angles, [-1, -1, -1], [1, 1, 1], [False, True, True], names) == []
    angles[:, 2] = 1.06
    assert public.outside(angles, [-1, -1, -1], [1, 1, 1], [True, True, True], names) == ["a", "c"]


def test_rms_summary_users():
    assert abs(public.rms(np.ones((4, 2)), np.zeros((4, 2))) - 1000) < 1e-9
    assert public.rms(np.array([[1.0, 0.0]]), np.zeros((1, 2)), slice(1, 2)) == 0
    rows = [{"all": {"none": 10, "stock": 8, "community": 5, "own": 4}},
            {"all": {"none": 10, "stock": 12, "community": 6, "own": 7}},
            {"all": {"none": 20, "stock": 15, "community": 9, "own": 3}}]
    med, wins = public.summary(rows, "all")
    assert med == {"none": 10, "stock": 12, "community": 6, "own": 4}
    assert wins == ["stock beats no model on 2 of 3", "community beats stock on 3 of 3",
                    "own fit beats stock on 3 of 3", "own fit beats community on 2 of 3"]
    assert public.one_per_user(["A/x", "b/y", "a/z", "c/w"]) == ["A/x", "b/y", "c/w"]


if __name__ == "__main__":
    test_outside()
    test_rms_summary_users()
    print("public arms tests passed")
