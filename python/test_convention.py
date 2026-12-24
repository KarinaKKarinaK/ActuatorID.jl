"""Plain-Python checks of actuatorid.convention (LeRobot's old and new SO-100/SO-101 calibration), no network, MuJoCo
or Julia: run with `python python/test_convention.py`."""

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from actuatorid import convention  # noqa: E402

NAMES = convention.NAMES
OLD_INFO = {"features": {"action": {"names": [f"main_{n}" for n in NAMES]}}}
NEW_INFO = {"features": {"action": {"names": [f"{n}.pos" for n in NAMES]}}}


def log(degrees):
    rad = np.radians(np.asarray(degrees, dtype=float))
    return {"t": np.arange(len(rad)) / 30, "commands": rad.copy(), "angles": rad}


def test_mapping():
    # old zero position (stretched out): the model's shoulder_lift +90 and elbow_flex -90, so101_new_calib.xml's frame
    out = convention.to_model([log([[0, 0, 0, 0, 0, 50]])], NAMES)[0]
    assert np.allclose(np.degrees(out["angles"][0]), [0, 90, -90, 0, 2.8, 50])
    # old rotated position (+90 everywhere): upper arm up (model 0), forearm forward (model 0), wrist down (model 90)
    out = convention.to_model([log([[90, 90, 90, 90, 90, 90]])], NAMES)[0]
    assert np.allclose(np.degrees(out["angles"][0]), [90, 0, 0, 90, 92.8, 90])
    assert np.allclose(out["commands"], out["angles"])
    # the old shoulder_lift range, about -10 to 190 deg, lands on the model's -100 to 100
    lift = np.degrees(convention.to_model([log([[0, -10, 0, 0, 0, 0], [0, 190, 0, 0, 0, 0]])], NAMES)[0]["angles"][:, 1])
    assert np.allclose(lift, [100, -100])


def test_koch():
    # LeRobot before 0.2's Koch rotated pose (+90 everywhere: upper arm up, forearm forward, gripper down) is the
    # Menagerie model's zero with the wrist down and the gripper open 90 deg
    koch = convention.KOCH
    mapped = convention.to_model([log([[0, 90, 90, 90, 0, 90], [0, 0, 0, 0, 0, 0]])], koch)[0]
    assert np.allclose(np.degrees(mapped["angles"][0]), [0, 0, 0, -90, 0, -90])
    assert np.allclose(np.degrees(mapped["angles"][1]), [0, -90, -90, 0, 0, 0])  # stretched out: upper arm forward
    info = {"features": {"action": {"names": [f"main_{n}" for n in NAMES]}}}
    found, _ = convention.detect(info, [log([[0, 110, 120, 40, 0, 30]] * 20)], koch)
    assert found == "old", found  # a usual Koch pose, stored: past pitch's range, inside once mapped


def test_names_say():
    assert convention.names_say(OLD_INFO) == "old"
    assert convention.names_say(NEW_INFO) == "new"
    assert convention.names_say({"features": {"action": {"names": {"motors": [f"main_{n}" for n in NAMES]}}}}) == "old"
    assert convention.names_say({}) is None


def walk(lift, elbow, n=200):
    """Samples sweeping shoulder_lift and elbow_flex over [lift] and [elbow] deg, the other joints near 0."""
    s = np.linspace(0, 1, n)
    return log(np.column_stack([10 * s, lift[0] + (lift[1] - lift[0]) * s, elbow[0] + (elbow[1] - elbow[0]) * s,
                                20 * s, 5 * s, 30 * s]))


def test_detect():
    old = [walk((20, 170), (40, 170))]  # an old-convention arm: past the model's lift and elbow ranges as stored
    found, why = convention.detect(OLD_INFO, old, NAMES)
    assert found == "old" and "shoulder_lift" in why, why
    assert convention.detect(NEW_INFO, old, NAMES)[0] is None  # data says old, names say 0.2: not applied
    assert convention.detect({}, old, NAMES)[0] is None
    new = [walk((-80, 60), (-60, 80))]
    assert convention.detect(NEW_INFO, new, NAMES)[0] == "new"
    assert convention.detect(OLD_INFO, new, NAMES)[0] == "new"  # in range as stored, out once mapped
    both = [walk((40, 60), (30, 60))]  # fits either way: unclear with old names
    assert convention.detect(OLD_INFO, both, NAMES)[0] is None
    assert convention.detect(NEW_INFO, both, NAMES)[0] == "new"
    neither = [walk((-300, 300), (-300, 300))]
    assert convention.detect(OLD_INFO, neither, NAMES)[0] is None
    assert convention.detect(OLD_INFO, old, NAMES, units="normalized")[0] is None


def test_apply():
    old = [walk((20, 170), (40, 170))]
    mapped, used = convention.apply(OLD_INFO, old, NAMES, "auto")
    assert used == "old" and abs(mapped[0]["angles"][0, 1] - math.radians(70)) < 1e-9
    kept, used = convention.apply(NEW_INFO, old, NAMES, "auto")
    assert used == "new" and kept is old
    assert convention.apply(OLD_INFO, old, NAMES, "new") == (old, "new")
    forced, used = convention.apply(NEW_INFO, old, NAMES, "old")
    assert used == "old" and np.allclose(forced[0]["angles"], mapped[0]["angles"])
    for bad in (lambda: convention.apply(OLD_INFO, old, NAMES, "maybe"),
                lambda: convention.apply(OLD_INFO, old, NAMES, "old", units="normalized")):
        try:
            bad()
            raise AssertionError("no ValueError")
        except ValueError:
            pass


if __name__ == "__main__":
    test_mapping()
    test_koch()
    test_names_say()
    test_detect()
    test_apply()
    print("convention tests passed")
