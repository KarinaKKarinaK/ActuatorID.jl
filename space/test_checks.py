"""Input checks of the Space (checks.py): python space/test_checks.py. Needs pandas only."""

import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))
import checks  # noqa: E402


def refused(function, *args):
    try:
        function(*args)
    except ValueError:
        return True
    return False


assert checks.dataset_id(" lerobot/so101_test ") == "lerobot/so101_test"
assert checks.dataset_id("https://huggingface.co/datasets/user/so-101.v2/") == "user/so-101.v2"
for bad in ("", "noslash", "a/b/c", "../etc", "user/..", "user/a--b", "user/-a", "user/a b", "user/a;rm", "x" * 97 + "/y"):
    assert refused(checks.dataset_id, bad), bad

assert checks.episodes("") == [0, 1, 2, 3]
assert checks.episodes("0, 5 7") == [0, 5, 7]
for bad in ("1", "0 1 2 3 4 5 6", "0 0", "-1 2", "a b", "1.5 2"):
    assert refused(checks.episodes, bad), bad

info = {"robot_type": "so101_follower", "total_episodes": 10, "total_frames": 9000, "fps": 30}  # 30 s episodes
assert checks.dataset_info("u/d", info, [0, 1, 2, 3]) == 3600
assert refused(checks.dataset_info, "u/d", info, [0, 10])
assert refused(checks.dataset_info, "u/d", {**info, "robot_type": "koch"}, [0, 1])
assert refused(checks.dataset_info, "u/d", {**info, "total_frames": checks.MAX_SAMPLES * 10}, [0, 1])  # too long

with tempfile.TemporaryDirectory() as folder:
    folder = Path(folder)
    a, b, txt, mixed = folder / "a.csv", folder / "b.CSV", folder / "c.txt", folder / "d.parquet"
    for path in (a, b, txt, mixed):
        path.write_text("t,angle_x\n0,0\n30.5,0\n")
    assert [p.name for p in checks.uploads([a, b])] == ["a.csv", "b.CSV"]
    assert refused(checks.uploads, [a])
    assert refused(checks.uploads, [a] * (checks.MAX_FILES + 1))
    assert refused(checks.uploads, [a, txt])
    assert refused(checks.uploads, [a, mixed])
    big = folder / "big.csv"
    with open(big, "wb") as file:
        file.truncate(int(checks.MAX_FILE_MB * 1e6) + 1)
    assert refused(checks.uploads, [a, big])
    assert checks.samples_of([a, b]) == 4
    long = folder / "long.csv"
    long.write_text("t\n" + "0\n" * (checks.MAX_SAMPLES - 1))
    assert refused(checks.samples_of, [a, long])
    no_t = folder / "no_t.csv"
    no_t.write_text("x\n1\n")
    assert refused(checks.samples_of, [no_t])

print("space input checks: ok")
