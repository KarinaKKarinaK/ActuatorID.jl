"""ActuatorID Space: an SO-100, SO-101 or Koch passport from a LeRobot dataset or uploaded logs, nothing to install.

Runs `actuatorid passport` in a subprocess, one fit at a time, in a temporary folder that is removed afterwards.
Nothing is uploaded anywhere: the only network use is downloading the public dataset you name.
"""

import html
import os
import queue
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import gradio as gr

import checks

REPO_URL = "https://github.com/KarinaKKarinaK/ActuatorID.jl"
FIT_TIMEOUT = 15 * 60      # seconds before a fit is stopped
# Wall time of a fit: about 30 s + 7.5 ms per sample on 2 threads of an Apple M4, times 2.5 for a cpu-basic Space (a guess).
STARTUP = 80               # seconds to start, load the compiled Julia package and download
PER_SAMPLE = 0.019         # seconds per sample (row) fitted
EXE = shutil.which("actuatorid") or str(Path(sys.executable).with_name("actuatorid"))
ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")

DOCS_URL = "https://karinakkarinak.github.io/ActuatorID.jl/dev/"
EXAMPLES = [["Tacoin/so101_pick_place_50", "0 1 2 3"], ["cagataydev/so101-tic-tac-toe", "0 1 2 3"]]

HEADER = f"""
<div class="aid-header">
  <h1>ActuatorID</h1>
  <p class="aid-tagline">Make your simulated SO-100, SO-101 or Koch move like the real one.</p>
  <p class="aid-badges">
    <a href="{REPO_URL}"><img alt="GitHub" src="https://img.shields.io/badge/GitHub-ActuatorID.jl-181717?logo=github"></a>
    <a href="https://pypi.org/project/actuatorid/"><img alt="PyPI" src="https://img.shields.io/pypi/v/actuatorid.svg?label=pip%20install%20actuatorid"></a>
    <a href="{DOCS_URL}"><img alt="Docs" src="https://img.shields.io/badge/docs-online-2ea44f"></a>
    <a href="{REPO_URL}/blob/main/LICENSE"><img alt="License: MIT" src="https://img.shields.io/badge/license-MIT-blue.svg"></a>
  </p>
  <img class="aid-demo" src="https://raw.githubusercontent.com/KarinaKKarinaK/ActuatorID.jl/main/docs/so101_three_arms.gif" alt="Animated MuJoCo replay of one run of a real SO-101: the real arm, the stock MuJoCo model and the calibrated model move side by side. The stock model's gripper is off by up to 51 mm, the calibrated one by 8 mm.">
  <p class="aid-caption">One real run, kept out of every fit, replayed in MuJoCo: the real arm, the stock model (gold) and the calibrated model (green).</p>
  <div class="aid-stats">
    <div><b>51 to 8 mrad</b><span>stock MuJoCo model against a real SO-101, before and after</span></div>
    <div><b>60 public arms</b><span>fitted values to compare yours with</span></div>
    <div><b>About 1 to 7 min</b><span>per fit, nothing to install</span></div>
  </div>
</div>
"""

HOW = f"""
### What it fits

For every joint: position gain, damping, friction, torque limit, rotor inertia, the servo's delay and the
firmware's acceleration ramp. These are what make the stock model drift away from a real arm, and what a
policy trained in simulation feels when it reaches the real one.

### How the fit is scored

The last episode (or file) is kept out of the fit. The page reports the error on it, next to the stock MuJoCo
model and the median of 60 public arms, so you can see whether the fit is worth using.

### What data works best

| Input | What you get |
|---|---|
| The recorded routine (`actuatorid calibrate --record PORT`, about three minutes) | the most reliable values |
| A teleoperation dataset at 30 to 60 fps | useful values; slow, smooth motion pins stiffness and delay less, and the page marks what it cannot pin |

Limits here: 2 to {checks.MAX_EPISODES} episodes, or 2 to {checks.MAX_FILES} files of up to {checks.MAX_FILE_MB} MB,
and {checks.MAX_SAMPLES} samples per fit. One fit runs at a time, so you may wait in a queue.
"""

USE = """
### In MuJoCo

```python
import mujoco, actuatorid
model = mujoco.MjModel.from_xml_path("so101_new_calib.xml")
data = mujoco.MjData(model)
servos = actuatorid.Servos(model, "my_arm.toml")   # fitted gains, delay and acceleration ramp
servos.reset(data)
for action in actions:
    servos(data, action)
    mujoco.mj_step(model, data)
```

### In Isaac Lab, mjlab or Genesis

```sh
pip install actuatorid
actuatorid export isaaclab my_arm.toml > my_arm_isaaclab.py    # also: mjlab, genesis
```

### Domain randomization

`actuatorid calibrate` also writes `my_arm_ranges.toml`, each value within two standard errors, to draw from at every reset.

### Your own arm, recorded

```sh
pip install "actuatorid[mujoco]"
actuatorid setup
actuatorid calibrate --record /dev/ttyACM0 --model so101
```
"""

ABOUT = f"""
ActuatorID is an open-source library (MIT) in Julia with a Python package. The code, benchmarks against
`mujoco.sysid` and BAM, and every number on this page are in the [GitHub repository]({REPO_URL}), each with the
script that produced it. Documentation: [{DOCS_URL}]({DOCS_URL}).

**Privacy.** Nothing you enter is stored or uploaded by this page. The only network use is downloading the public
dataset you name. Logs are deleted after the fit; results are kept for an hour so you can download them.

**Share your values.** The passport page explains how to add your arm to the public values dataset
[karinakk/actuatorid-values](https://huggingface.co/datasets/karinakk/actuatorid-values), by pull request.

Questions and bug reports: [GitHub issues]({REPO_URL}/issues).
"""

CSS = """
.aid-header {text-align: center; padding: 8px 0 4px}
.aid-header h1 {font-size: 2.4em; margin-bottom: 0; font-weight: 700; letter-spacing: -0.02em}
.aid-tagline {font-size: 1.15em; opacity: 0.8; margin-top: 4px}
.aid-badges img {display: inline; margin: 0 2px}
.aid-demo {display: block; width: 100%; max-width: 860px; margin: 12px auto 4px; border-radius: 8px}
.aid-caption {text-align: center; font-size: 0.9em; opacity: 0.75; margin: 0 0 12px}
.aid-stats {display: flex; gap: 12px; justify-content: center; flex-wrap: wrap; margin-top: 12px}
.aid-stats div {border: 1px solid var(--border-color-primary); border-radius: 8px; padding: 10px 16px; min-width: 200px}
.aid-stats b {display: block; font-size: 1.2em}
.aid-stats span {font-size: 0.85em; opacity: 0.75}
"""


def environment(job):
    """Environment of the fit: no tokens, Hugging Face downloads into the job folder."""
    env = {k: v for k, v in os.environ.items() if k not in ("HF_TOKEN", "HUGGING_FACE_HUB_TOKEN", "HF_API_TOKEN")}
    env.update(HF_HOME=str(job / "hf"), HF_HUB_DISABLE_IMPLICIT_TOKEN="1", HF_HUB_DISABLE_TELEMETRY="1", NO_COLOR="1",
               PYTHONUNBUFFERED="1")
    return env


def dataset_samples(repo, chosen, job):
    """Read meta/info.json of `repo` (a few kB) and check it before the fit downloads any episode."""
    import json

    from huggingface_hub import hf_hub_download

    try:
        path = hf_hub_download(repo, "meta/info.json", repo_type="dataset", cache_dir=str(job / "hf"), token=False)
    except Exception as error:  # not found, gated, private, offline
        first = (str(error).strip().splitlines() or [type(error).__name__])[0]
        raise ValueError(f"could not read {repo}/meta/info.json: is it a public LeRobot dataset? ({first[:200]})") from error
    return checks.dataset_info(repo, json.loads(Path(path).read_text()), chosen)


def expected(samples):
    """Expected wall time of a fit, as text."""
    total = STARTUP + PER_SAMPLE * samples
    return f"about {max(1, round(total / 60))} minute{'s' if total >= 90 else ''}"


def run(command, env, cwd):
    """Run `command`, yielding (elapsed seconds, all output lines so far) every few seconds, then (elapsed, lines, exit code)."""
    began, lines, lines_in = time.time(), [], queue.Queue()
    process = subprocess.Popen(command, cwd=cwd, env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                               bufsize=1, errors="replace")

    def read():
        for line in process.stdout:
            lines_in.put(line)
        lines_in.put(None)

    threading.Thread(target=read, daemon=True).start()
    done = False
    try:
        while not done:
            try:
                line = lines_in.get(timeout=3)
                done = line is None
                if line:
                    lines.extend(part for part in ANSI.sub("", line).replace("\r", "\n").splitlines() if part.strip())
            except queue.Empty:
                pass
            if time.time() - began > FIT_TIMEOUT:
                process.kill()
                lines.append(f"error: stopped after {FIT_TIMEOUT // 60} minutes")
                break
            yield time.time() - began, lines, None
        yield time.time() - began, lines, process.wait()
    finally:
        if process.poll() is None:
            process.kill()


def fit(source, repo, episode_text, files, arm):
    """The Fit button: check the input, run the passport, show it. Yields (status, passport html, files)."""
    job = Path(tempfile.mkdtemp(prefix="actuatorid-"))
    try:
        try:
            if source == "Hugging Face dataset":
                repo = checks.dataset_id(repo)
                chosen = checks.episodes(episode_text)
                yield f"Checking {repo} ...", None, None
                samples = dataset_samples(repo, chosen, job)
                name = re.sub(r"\W+", "_", repo.split("/")[-1]).strip("_") or "my_arm"
                args = ["--hf-dataset", repo, "--episodes", *map(str, chosen)]
            else:
                paths = checks.uploads(files)
                samples = checks.samples_of(paths)
                logs = job / "logs"
                logs.mkdir()
                args = []
                for i, path in enumerate(paths):  # keep the names, made safe, in the given order
                    safe = re.sub(r"[^A-Za-z0-9._-]+", "_", path.stem)[:60] or "log"
                    copy = logs / f"{i:02d}_{safe}{path.suffix.lower()}"
                    shutil.copyfile(path, copy)
                    args.append(str(copy))
                name = "my_arm"
        except ValueError as problem:
            yield f"**Cannot fit:** {problem}", None, None
            return

        out = job / "out"
        out.mkdir()
        arm_name = "koch" if arm.startswith("Koch") else "so100" if arm.startswith("SO-100") else "so101"
        command = [EXE, "passport", *args, "--arm", arm_name, "--out", str(out / name)]
        if arm_name == "so101":
            command += ["--model", "so101"]
        if arm_name == "koch":  # Dynamixel; the public Koch datasets are LeRobot before 0.2, in degrees
            command += ["--servos", "dynamixel", "--units", "degrees", "--calibration", "old"]
        wait = expected(samples)
        code = None
        for elapsed, lines, code in run(command, environment(job), job):
            tail = "\n".join(lines[-12:])
            yield f"Fitting, {elapsed:.0f} s so far, {wait} in all.\n\n```\n{tail}\n```", None, None
        html_path = out / f"{name}_passport.html"
        if code != 0 or not html_path.exists():
            errors = [l for l in lines if l.startswith(("error:", "hint:", "note:"))] or lines[-8:]
            yield "**The fit stopped.**\n\n```\n" + "\n".join(errors[-10:]) + "\n```", None, None
            return
        page = html_path.read_text()
        frame = (f'<iframe srcdoc="{html.escape(page, quote=True)}" sandbox="" '
                 'style="width:100%;height:1400px;border:1px solid #ccc;border-radius:6px"></iframe>')
        downloads = [str(p) for p in (out / f"{name}.toml", out / f"{name}.xml", out / f"{name}_passport.toml", html_path)
                     if p.exists()]
        yield (f"Done in {elapsed:.0f} s. Download the values (`{name}.toml`), the MuJoCo actuators (`{name}.xml`) "
               "and the passport below."), frame, downloads
    finally:
        shutil.rmtree(job, ignore_errors=True)


def build():
    theme = gr.themes.Soft(primary_hue="green", neutral_hue="slate",
                           font=[gr.themes.GoogleFont("Inter"), "ui-sans-serif", "system-ui", "sans-serif"],
                           font_mono=[gr.themes.GoogleFont("JetBrains Mono"), "ui-monospace", "monospace"])
    with gr.Blocks(title="ActuatorID: servo calibration for SO-100, SO-101 and Koch", theme=theme, css=CSS,
                   delete_cache=(1800, 3600)) as demo:
        gr.HTML(HEADER)
        with gr.Tabs():
            with gr.Tab("Fit your arm"):
                source = gr.State("Hugging Face dataset")
                with gr.Row(equal_height=False):
                    with gr.Column(scale=2):
                        gr.Markdown("### 1. Your data")
                        with gr.Tabs():
                            with gr.Tab("LeRobot dataset") as hub_tab:
                                repo = gr.Textbox(label="Dataset id on the Hugging Face Hub", placeholder="user/so101_dataset",
                                                  info="A public dataset of an SO-100, SO-101 or Koch v1.1 follower arm (Koch: recorded with LeRobot before 0.2)")
                                episode_text = gr.Textbox(label="Episodes", value="0 1 2 3",
                                                          info=f"2 to {checks.MAX_EPISODES}, the last one is kept out to score the fit")
                                gr.Examples(EXAMPLES, [repo, episode_text], label="Try one")
                            with gr.Tab("Upload logs") as upload_tab:
                                files = gr.File(label="CSVs from actuatorid calibrate --record, or LeRobot parquet files",
                                                file_count="multiple", file_types=list(checks.SUFFIXES), type="filepath")
                                gr.Markdown(f"2 to {checks.MAX_FILES} files, up to {checks.MAX_FILE_MB} MB each. "
                                            "The last file is kept out to score the fit.")
                        gr.Markdown("### 2. Your arm")
                        arm = gr.Radio(["SO-101", "SO-100", "Koch v1.1"], value="SO-101", label="Arm", show_label=False)
                        button = gr.Button("Fit", variant="primary", size="lg")
                        gr.Markdown("A fit takes one to seven minutes. Keep this tab open.")
                    with gr.Column(scale=3):
                        gr.Markdown("### 3. Results")
                        status = gr.Markdown("Pick a dataset or upload logs, then press **Fit**.")
                        downloads = gr.File(label="Download: values (TOML), MuJoCo actuators (XML), passport",
                                            file_count="multiple", interactive=False)
                with gr.Accordion("Passport", open=True):
                    passport = gr.HTML()
            with gr.Tab("How it works"):
                gr.Markdown(HOW)
            with gr.Tab("Use the results"):
                gr.Markdown(USE)
            with gr.Tab("About"):
                gr.Markdown(ABOUT)

        hub_tab.select(lambda: "Hugging Face dataset", None, source)
        upload_tab.select(lambda: "Upload logs", None, source)
        button.click(fit, [source, repo, episode_text, files, arm], [status, passport, downloads], concurrency_limit=1)
    return demo


if __name__ == "__main__":
    build().queue(max_size=10).launch(server_name="0.0.0.0", server_port=int(os.environ.get("PORT", 7860)))
