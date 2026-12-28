"""The command line conventions of every actuatorid command: help, plain output with NO_COLOR, colour only when
forced, and user errors as one error line, a hint and exit 2. No Julia, no serial port, no network."""

import contextlib
import io
import os
import re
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
    assert 2 <= len(examples) <= 3 and all(e.startswith(f"  actuatorid {name} ") for e in examples), (name, examples)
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
assert err.getvalue().startswith("fitting 3 log(s)" + " " * 34 + "  done ") and "\r" not in err.getvalue(), err.getvalue()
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

# stage lines with a fake clock: text, status from the same column, the time taken
import doctest  # noqa: E402
import json  # noqa: E402
import time  # noqa: E402
import tomllib  # noqa: E402
from types import SimpleNamespace  # noqa: E402

from actuatorid import calibrate, cli, convention, hub, models, passport, record  # noqa: E402

ticks = iter([0.0, 41.2, 41.2, 41.9, 50.0, 52.3])
ui.clock = lambda: next(ticks)
err = io.StringIO()
with contextlib.redirect_stderr(err):
    with ui.progress("setting up Julia (first run only, about 2 minutes)") as step:
        step.next("installing packages")
    with ui.progress("downloading user/repo metadata") as step:
        step.detail = "24 files, 1.2 MB"
assert err.getvalue() == """\
setting up Julia (first run only, about 2 minutes)  done 41 s
installing packages                                 done 0.7 s
downloading user/repo metadata                      done 24 files, 1.2 MB, 2.3 s
""", err.getvalue()
ui.clock = time.monotonic
assert [ui.elapsed(s) for s in (0.84, 41.2, 125)] == ["0.8 s", "41 s", "2 min 5 s"]
print("stages: ok")

# Hugging Face downloads: progress bars off, their output (written straight to fd 2, with carriage returns) kept in
# the log, one line of ours instead; a second run says it used the cache
import huggingface_hub  # noqa: E402

with tempfile.TemporaryDirectory() as folder:
    os.environ["XDG_CACHE_HOME"] = folder
    snap = Path(folder, "snap")
    (snap / "meta").mkdir(parents=True)

    def fake(repo, repo_type, allow_patterns):
        assert os.environ["HF_HUB_DISABLE_PROGRESS_BARS"] == "1" and huggingface_hub.utils.are_progress_bars_disabled()
        os.write(2, b"\rFetching 24 files: 100%|####| 24/24\rDownload complete: | 0.00B\n")
        if not (snap / "meta" / "info.json").exists():  # a second run finds it in the cache
            (snap / "meta" / "info.json").write_text("{}" * 300)
        return str(snap)

    real, huggingface_hub.snapshot_download = huggingface_hub.snapshot_download, fake
    try:
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            hub.download("user/repo", ["meta/*"])
            old = time.time() - 3600
            os.utime(snap / "meta" / "info.json", (old, old))
            hub.download("user/repo", ["meta/*"])
    finally:
        huggingface_hub.snapshot_download = real
    lines = err.getvalue().splitlines()
    assert "\r" not in err.getvalue() and "Fetching" not in err.getvalue(), err.getvalue()
    assert re.fullmatch(r"downloading user/repo metadata +done 1 file, 600 B, \d\.\d s", lines[0]), lines
    assert re.fullmatch(r"downloading user/repo metadata +using cached copy, \d\.\d s", lines[1]), lines
    assert "Fetching 24 files" in Path(folder, "actuatorid", "download.log").read_text()
    del os.environ["XDG_CACHE_HOME"]
print("downloads: ok")

# plain messages: the calibration convention, units, ports, values the logs do not pin
assert convention.describe("new", "angles inside the model's ranges as stored") == "new (LeRobot 0.2+), angles inside the model's ranges as stored"
assert convention.describe(None, "x").startswith("unclear: ")
for module in (convention, record, passport, models, calibrate):
    failed, _ = doctest.testmod(module)
    assert failed == 0, module.__name__
line = calibrate.not_pinned_line([{"name": "wrist_roll", "stderr": {"delay": float("inf"), "kp": 0.5, "kv": float("nan")}}])
assert line.startswith("not pinned: wrist_roll delay. ") and "faster moves or a load" in line, line
line = calibrate.not_pinned_line([{"name": "a", "stderr": {"kp": float("inf"), "delay": float("inf")}}])
assert line.startswith("error bars: none for this fit"), line
assert calibrate.not_pinned_line([{"name": "a", "stderr": {"kp": 0.5}}]) is None
assert ui.not_pinned(0.02, float("inf"), "20") == "not pinned" and ui.not_pinned(0.02, 0.001, "20") == "20"
assert record.port_list(lambda: []).startswith("no serial ports found")
print("messages: ok")

# one entry point: actuatorid --help lists every command, --version, and the aliases still run
done = subprocess.run([sys.executable, "-m", "actuatorid.cli", "--help"], capture_output=True, text=True)
assert done.returncode == 0 and all(re.search(rf"^\s+{name}\b", done.stdout, re.M) for name in cli.COMMANDS), done.stdout
done = subprocess.run([sys.executable, "-m", "actuatorid.cli", "--version"], capture_output=True, text=True)
assert done.stdout.strip() == f"actuatorid {ui.version()}", done.stdout
done = subprocess.run([sys.executable, "-m", "actuatorid.cli", "check", "--help"], capture_output=True, text=True)
assert done.returncode == 0 and done.stdout.startswith("usage: actuatorid check "), done.stdout[:80]
done = subprocess.run([sys.executable, "-m", "actuatorid.cli", "setup", "--help"], capture_output=True, text=True)
assert done.returncode == 0 and "--verbose" in done.stdout, done.stdout
for name in ("calibrate", "passport", "drift", "lerobot"):
    assert "--verbose" in run(name, "--help").stdout, name
print("entry point: ok")

# the Julia package is pinned, so Python and Julia match and nothing refetches: to a full commit between releases,
# to the tag v<version> of this Python package at a release
here = Path(__file__).parent
pinned = json.loads((here / "actuatorid" / "juliapkg.json").read_text())["packages"]["ActuatorID"]["rev"]
release = "v" + tomllib.loads((here / "pyproject.toml").read_text())["project"]["version"]
assert pinned == release or re.fullmatch(r"[0-9a-f]{40}", pinned), pinned
print("julia pin: ok")

# passport: a value the logs do not pin still shows, with a "*" and one footnote
from actuatorid.passport import next_to
loose = next_to([{"name": "elbow_flex", "values": {"kp": 15.5, "friction": 0.2, "delay": 0.001},
                  "stderr": {"kp": float("inf"), "friction": 0.01, "delay": 0.001}}],
                {"elbow_flex": {"kp": [9.0, 14.0, 17.0], "friction": [0.1, 0.2, 0.3], "delay": [0.01, 0.012, 0.015]}})
assert "15.5*" in loose and "0.200 " in loose and "* not pinned by these logs" in loose, loose
none = next_to([{"name": "elbow_flex", "values": {"kp": 15.5, "friction": 0.2, "delay": 0.001},
                 "stderr": {"kp": float("inf"), "friction": float("inf"), "delay": float("inf")}}], {})
assert "none of these values is pinned" in none and "--record" in none, none
print("passport not pinned marker: ok")

# a cached model prints one plain line, not a download line
import io, contextlib, tempfile, os
from actuatorid import models, ui
with tempfile.TemporaryDirectory() as tmp:
    os.environ["XDG_CACHE_HOME"] = tmp
    spec = models.MODELS["so101"]
    root = ui.cache_dir() / "models" / f"so101-{spec['commit'][:7]}"
    root.mkdir(parents=True); (root / ".complete").touch()
    err = io.StringIO()
    with contextlib.redirect_stderr(err):
        path = models.fetch("so101")
    assert path == root / spec["file"] and "cached" in err.getvalue() and "downloading" not in err.getvalue(), err.getvalue()
print("cached model line: ok")

# a port that does not exist is a user error before the arm is asked to move: exit 2, no prompt, no traceback
done = subprocess.run([sys.executable, "-m", "actuatorid.cli", "calibrate", "--record", "/dev/no-such-port", "--out", "x"],
                      capture_output=True, text=True, stdin=subprocess.DEVNULL, env={**os.environ, "NO_COLOR": "1"})
if sys.platform != "win32":  # Windows ports are COM names, so a /dev path is not checked there
    assert done.returncode == 2 and "error: no serial port /dev/no-such-port" in done.stderr and "start?" not in done.stderr, done.stderr
    print("missing port: ok")
