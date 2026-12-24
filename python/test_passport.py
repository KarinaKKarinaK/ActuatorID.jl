"""actuatorid-passport and actuatorid-drift on the repository's SO-101 logs, no serial port, no network: python test_passport.py

The first part needs no Julia. The second fits (set ACTUATORID_JL_PATH to a checkout to use its Julia package), with
--hf-dataset answered from the local logs, and a small MuJoCo model standing in for the stock one.
"""

import math
import re
import sys
import tempfile
from contextlib import redirect_stdout
from io import StringIO
from pathlib import Path

from actuatorid import calibrate, drift, hub, passport
from actuatorid.sim import load_values

ROOT = Path(__file__).resolve().parent.parent
LOGS = sorted(str(p) for p in (ROOT / "hardware" / "logs").glob("so101_arm_*.csv"))
NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
tmp = Path(tempfile.mkdtemp())


def run(main, argv):
    out = StringIO()
    with redirect_stdout(out):
        try:
            code = main(argv)
        except SystemExit as stop:
            code = stop.code
    return code, out.getvalue()


# two passport files, no fitting: kp of elbow_flex up 9% with tight error bars, the delay of wrist_flex 8 ms longer
def joint(name, kp, delay, kp_error=0.1):
    return {"name": name, "values": {"kp": kp, "delay": delay, "friction": 0.1}, "stderr": {"kp": kp_error, "delay": 0.0005, "friction": math.inf}}


earlier = {"metadata": {"date": "2026-12-15", "arm": "so101"}, "joints": [joint("elbow_flex", 17.0, 0.013), joint("wrist_flex", 16.0, 0.010)]}
today = {"metadata": {"date": "2026-12-24", "arm": "so101"}, "joints": [joint("elbow_flex", 18.5, 0.013), joint("wrist_flex", 16.1, 0.018)]}
passport.save_summary(earlier, tmp / "earlier_passport.toml")
passport.save_summary(today, tmp / "today_passport.toml")
assert load_values(str(tmp / "earlier_passport.toml"))["elbow_flex"]["stderr"] == {"kp": 0.1, "delay": 0.0005, "friction": math.inf}

code, text = run(drift.main, [str(tmp / "earlier_passport.toml"), str(tmp / "today_passport.toml"), "--relative", "0.05"])
assert code == 1, (code, text)
assert "elbow_flex: kp 9% higher than on 2026-12-15 (18.5, was 17; beyond the 3 sigma band)" in text, text
assert "wrist_flex: delay 8.0 ms longer than on 2026-12-15 (18 ms, was 10 ms; beyond the 3 sigma band)" in text, text
assert "wrist_flex: kp" not in text and "friction" not in text.split("\n\n")[-1]  # 0.6%: noise; friction has no finite error bar
assert re.search(r"^  wrist_flex  friction +N m +0\.1 +0\.1 +\+0%  n/a$", text, re.M) and re.search(r"^  wrist_flex  delay +ms +10\.0 +18\.0 +\+80%  drift$", text, re.M), text
assert "2 of 4 values with error bars drifted; 2 without error bars not judged" in text, text
code, text = run(drift.main, [str(tmp / "earlier_passport.toml"), str(tmp / "today_passport.toml")])  # 9% is under the default 15%
assert code == 1 and "elbow_flex: kp" not in text and "wrist_flex: delay" in text, text
code, text = run(drift.main, [str(tmp / "earlier_passport.toml"), str(tmp / "earlier_passport.toml")])
assert code == 0 and text.split("\n\n")[-1].startswith("no drift since 2026-12-15: 4 values"), text
code, _ = run(drift.main, [str(tmp / "earlier_passport.toml")])
assert code == 2  # nothing to compare with

# a plain values file (no error bars, no date) against today's passport: only today's error bars make the band
plain = tmp / "plain.toml"
plain.write_text('[[joint]]\nname = "elbow_flex"\nkp = 17.0\ndelay = 0.013\n')
code, text = run(drift.main, [str(plain), str(tmp / "today_passport.toml"), "--relative", "0.05"])
assert code == 1 and "elbow_flex: kp 9% higher" in text, text

# a values file plus new logs: fitted through actuatorid-calibrate first (stubbed here: no Julia)
seen = []


def fake_main(argv, keep):
    seen.append(argv)
    keep.update(result={"joints": today["joints"]})


real_main, calibrate.main = calibrate.main, fake_main
code, text = run(drift.main, [str(tmp / "earlier_passport.toml"), "--logs", *LOGS, "--out", str(tmp / "fit")])
calibrate.main = real_main
assert code == 1 and seen[0][:len(LOGS)] == LOGS and "--no-ranges-per-log" in seen[0] and "wrist_flex: delay" in text, (seen, text)

steps = passport.share_steps(tmp / "arm_passport.toml", "arm")
assert "hf upload karinakk/actuatorid-values arm_passport.toml contributed/arm_passport.toml --repo-type dataset --create-pr" in steps, steps
spread, arms = passport.load_spread()
assert arms == 60 and list(spread) == NAMES
assert "juliacall" not in sys.modules
print("drift command and passport helpers: ok")

# the whole passport: --hf-dataset answered from the local logs, a small model as the stock one, --before and --share
from actuatorid.calibrate import read_logs  # noqa: E402

asked = []


def local_hub(repo, names, units, range_deg=None, chosen=None, calibration="new"):
    asked.append(repo)
    return read_logs(LOGS, names)


hub.logs = local_hub
bodies = "".join(f'<body name="link{i}" pos="0 0 0.05"><joint name="{n}" axis="0 1 0" range="-3.1 3.1" armature="0.05" damping="0.5"/>'
                 f'<geom type="capsule" size="0.01" fromto="0 0 0 0 0 0.05" mass="0.05"/>' for i, n in enumerate(NAMES)) + "</body>" * 6
motors = "".join(f'<position name="{n}" joint="{n}" kp="10" forcerange="-3 3" forcelimited="true"/>' for n in NAMES)
(tmp / "stock.xml").write_text(f'<mujoco><compiler angle="radian"/><option timestep="0.002"/><worldbody>{bodies}</worldbody><actuator>{motors}</actuator></mujoco>')
out = tmp / "arm"
code, text = run(passport.main, ["--hf-dataset", "user/so101_logs", "--units", "degrees", "--model", str(tmp / "stock.xml"), "--out", str(out),
                                 "--before", str(ROOT / "python" / "actuatorid" / "so101_calibrated.toml"), "--share"])
print(text)
assert code == 0 and asked == ["user/so101_logs"], code
summary = load_values(f"{out}_passport.toml")
assert list(summary) == NAMES
for name, values in summary.items():
    assert {"kp", "delay", "friction"} <= set(values) and set(values["heldout"]) == {"none", "fitted", "community", "stock"}, values
    assert values["heldout"]["fitted"] < values["heldout"]["none"], (name, values["heldout"])
    assert {"kp", "delay", "friction"} <= set(values["stderr"])
page = Path(f"{out}_passport.html").read_text()
for part in ("<h2>Fitted values</h2>", "<h2>What this means</h2>", "public arms", "<h2>Since the last passport</h2>", "actuatorid-export isaaclab arm.toml",
             "--create-pr", "Hugging Face dataset user/so101_logs", "stock model", "sts3215-community"):
    assert part in page, part
assert page.count("<svg") == 2 and "<script" not in page and str(tmp) not in page  # self-contained, no local paths
assert "What the values mean, next to 60 public arms" in text and "hf upload" in text and "values with error bars" in text
assert Path(f"{out}.toml").exists() and Path(f"{out}_isaaclab.py").exists()  # actuatorid-calibrate's files too
code, text = run(drift.main, [f"{out}_passport.toml", f"{out}_passport.toml"])
assert code == 0 and "\nno drift since " in text, text
# a delay at 0 gets no error bar of its own, but leaves the others finite: most values are judged
judged = int(re.search(r"(\d+) values with error bars compared", text).group(1))
assert judged >= 7 * len(NAMES) // 2, text
print("passport: ok")
