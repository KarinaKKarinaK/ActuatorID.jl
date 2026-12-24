"""The command line conventions of every actuatorid command: help, plain output with NO_COLOR, colour only when
forced, and user errors as one error line, a hint and exit 2. No Julia, no serial port, no network."""

import contextlib
import io
import os
import subprocess
import sys
import tempfile
from pathlib import Path

os.environ["NO_COLOR"] = "1"
os.environ.pop("FORCE_COLOR", None)
os.environ["COLUMNS"] = "100"

from actuatorid import check, drift, ui  # noqa: E402

COMMANDS = {
    "calibrate": ["input (logs, a Hugging Face dataset or a recording):", "recording:", "model:", "output:"],
    "check": ["data:", "model:"],
    "passport": ["input (logs, a recording or a Hugging Face dataset):", "fit:", "report:"],
    "drift": ["fit today's values first:", "what counts as drift:"],
    "export": [],
    "lerobot": [],
}


def run(module, *args):
    env = dict(os.environ, NO_COLOR="1", COLUMNS="100")
    env.pop("FORCE_COLOR", None)
    return subprocess.run([sys.executable, "-m", f"actuatorid.{module}", *args], capture_output=True, text=True, env=env, timeout=120)


# --help: one-line description, grouped options, examples in the epilog, no colour
for name, groups in COMMANDS.items():
    done = run(name, "--help")
    text = done.stdout
    assert done.returncode == 0 and "\x1b[" not in text, (name, done.stderr)
    usage, description = text.split("\n\n")[:2]
    assert usage.startswith("usage: ") and "\n" not in description and description.endswith(("." , "?", "Julia needed.")), (name, description)
    positions = [text.index("\n" + g + "\n") for g in groups]
    assert positions == sorted(positions), (name, groups)
    examples = text.split("examples:\n")[1].rstrip().splitlines()
    assert 2 <= len(examples) <= 3 and all(e.startswith(f"  actuatorid-{name} ") for e in examples), (name, examples)
    if name in ("calibrate", "check", "passport", "drift", "lerobot"):
        assert "-q, --quiet" in text, name
print("help: ok")

# rendering, plain with NO_COLOR: a stable snapshot
rows = [("elbow_flex", "kp", 18.5, 16.0, 15.6, 0.3, True), ("elbow_flex", "delay", 0.021, 0.020, 5.0, 0.001, False),
        ("gripper", "acceleration", 40.0, 40.0, 0.0, float("nan"), None)]
assert drift.table(rows) == """\
  joint       value         unit     before  after  change  verdict
  ----------  ------------  -------  ------  -----  ------  -------
  elbow_flex  kp            N m/rad      16   18.5    +16%  drift
  elbow_flex  delay         ms         20.0   21.0     +5%  ok
  gripper     acceleration  rad/s^2      40     40     +0%  n/a

drifted: elbow_flex""", drift.table(rows)
joint = {"name": "wrist_flex", "command": (-60.0, 60.0), "state": (-58.2, 59.0), "gap": 1.8, "at_limit": 0.004, "offset": 0.7,
         "delay_ms": 96.0, "outside": None}
assert check.table([joint]) == """\
  joint       command        state          range gap  at limit  offset  delay
              deg            deg                  deg         %     deg     ms
  ----------  -------------  -------------  ---------  --------  ------  -----
  wrist_flex  -60.0 to 60.0  -58.2 to 59.0        1.8       0.4    +0.7     96""", check.table([joint])
table = ui.table(["joint", "no model", "fitted", "kp", "delay"], [["shoulder_pan", "57.8", "3.7", "38.7", ui.ms(0.0)],
                                                                   ["elbow_flex", "58.9", "5.2", "29.9", ui.ms(0.0043)]],
                 units=["", "mrad", "mrad", "N m/rad", "ms"], footer=[["all joints", "59.3", "4.7", "", ""]])
assert table == """\
  joint         no model  fitted       kp  delay
                    mrad    mrad  N m/rad     ms
  ------------  --------  ------  -------  -----
  shoulder_pan      57.8     3.7     38.7      0
  elbow_flex        58.9     5.2     29.9      4
  ------------  --------  ------  -------  -----
  all joints        59.3     4.7""", table
summary = ui.section("Summary") + "\n" + ui.fields([("held-out error", f"{ui.mrad(0.0047)} mrad RMS (no model 59.3)"),
                                                  ("wrote", "my_arm.toml (values)\nmy_arm.xml (MuJoCo actuators)"), ("skipped", None)])
assert summary == """
Summary
  held-out error  4.7 mrad RMS (no model 59.3)
  wrote           my_arm.toml (values)
                  my_arm.xml (MuJoCo actuators)""", summary
print("rendering: ok")

# colour: only when forced, and NO_COLOR wins
assert "\x1b[" not in ui.mark("fail") + ui.section("Summary")
os.environ.pop("NO_COLOR")
assert not ui.color(io.StringIO())  # not a terminal
os.environ["FORCE_COLOR"] = "1"
assert ui.mark("fail") == "\x1b[31mfail\x1b[0m" and ui.mark("ok") == "\x1b[32mok\x1b[0m" and "\x1b[1m" in ui.section("Summary")
assert ui.width(ui.mark("warn")) == 4 and ui.table(["a", "b"], [[ui.mark("ok"), "1"]]).splitlines()[2] == "  \x1b[32mok\x1b[0m  1"
os.environ["NO_COLOR"] = "1"
assert ui.mark("fail") == "fail"
os.environ.pop("FORCE_COLOR")
print("colour: ok")

# progress: no spinner off a terminal, one line with the time; nothing with --quiet
err = io.StringIO()
with contextlib.redirect_stderr(err), ui.progress("fitting 3 log(s)"):
    pass
assert err.getvalue().startswith("fitting 3 log(s): done in ") and "\r" not in err.getvalue(), err.getvalue()
ui.QUIET = True
err = io.StringIO()
with contextlib.redirect_stderr(err), ui.progress("fitting"):
    ui.info("a note")
ui.QUIET = False
assert err.getvalue() == ""
print("progress: ok")

# user errors: one error line and a hint on stderr, exit 2, no traceback, nothing on stdout
with tempfile.TemporaryDirectory() as folder:
    firmware = Path(folder) / "fw.toml"
    firmware.write_text('model = "firmware"\n')
    log = Path(folder) / "a.csv"
    log.write_text("t,command_shoulder_pan\n0,0\n")
    cases = [("check", "nope.csv"), ("check", "a.csv", "--hf-dataset", "user/repo"),
             ("calibrate", "nope.csv", "other.csv", "--out", "x"), ("calibrate", "--hf-dataset", "user/repo", "--out", "x"),
             ("calibrate", str(log), str(log), "--out", str(Path(folder) / "x")),
             ("export", "mjlab", "nope.toml"), ("export", "isaaclab", str(firmware)),
             ("lerobot", "nope.parquet", "--out", "x"), ("drift", "nope.toml", "other.toml"),
             ("passport", "--full", "a.csv", "--out", "x"), ("calibrate", "--units", "kelvin", "a.csv", "--out", "x")]
    for module, *args in cases:
        done = run(module, *args)
        lines = done.stderr.strip().splitlines()
        assert done.returncode == 2 and done.stdout == "" and "Traceback" not in done.stderr, (module, args, done.returncode, done.stdout, done.stderr)
        assert lines[-2].startswith("error: ") and lines[-1].startswith("hint: "), (module, args, done.stderr)
    assert "error: nope.csv" in run("calibrate", "nope.csv", "other.csv", "--out", "x").stderr
    assert "sim2servo" in run("export", "isaaclab", str(firmware)).stderr
print("user errors: ok")


# an unexpected error: its traceback and where to report it, exit 1
@ui.command
def broken(argv=None):
    raise ZeroDivisionError("a bug")


err = io.StringIO()
with contextlib.redirect_stderr(err):
    try:
        broken([])
        raise AssertionError("no exit")
    except SystemExit as stop:
        assert stop.code == 1
assert "Traceback" in err.getvalue() and ui.ISSUES in err.getvalue(), err.getvalue()
print("unexpected errors: ok")
