"""ActuatorID Space: an SO-100 or SO-101 passport from a LeRobot dataset or uploaded logs, nothing to install.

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

ABOUT = f"""
# ActuatorID passport

Fits the gains, torque limit, friction, delay and rotor inertia of every joint of an SO-100 or SO-101 arm from
logged motion, and scores the fit on a log it never saw, next to the stock MuJoCo model and 60 public arms.
This page runs [ActuatorID]({REPO_URL}) (`pip install actuatorid`, MIT). It runs on a free 2-core machine,
one fit at a time, so you may wait in a queue.

**Caveats.** Values fitted from teleoperation at 30 to 60 fps are less pinned than values from a recorded test
routine: slow, smooth motion says little about stiffness and delay. For your own arm, record the routine with
`actuatorid calibrate --record PORT` (about three minutes) and upload the CSVs here, or run it locally.
Values the data cannot pin are marked on the page.

Nothing you enter is stored or uploaded by this page. Logs are deleted after the fit; results are kept for an hour so you can download them.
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
        arm_name = "so100" if arm.startswith("SO-100") else "so101"
        command = [EXE, "passport", *args, "--arm", arm_name, "--out", str(out / name)]
        if arm_name == "so101":
            command += ["--model", "so101"]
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
    with gr.Blocks(title="ActuatorID", delete_cache=(1800, 3600)) as demo:
        gr.Markdown(ABOUT)
        with gr.Row():
            with gr.Column():
                source = gr.Radio(["Hugging Face dataset", "Upload logs"], value="Hugging Face dataset", label="Input")
                repo = gr.Textbox(label="LeRobot dataset id (SO-100 or SO-101 follower)", placeholder="user/so101_dataset")
                episode_text = gr.Textbox(label=f"Episodes (2 to {checks.MAX_EPISODES}, the last is kept out to score the fit)",
                                          value="0 1 2 3")
                files = gr.File(label=f"Logs: CSVs from actuatorid calibrate --record, or LeRobot parquet files "
                                      f"(2 to {checks.MAX_FILES}, up to {checks.MAX_FILE_MB} MB each, the last is kept out)",
                                file_count="multiple", file_types=list(checks.SUFFIXES), type="filepath", visible=False)
                arm = gr.Radio(["SO-101", "SO-100"], value="SO-101", label="Arm")
                button = gr.Button("Fit", variant="primary")
                gr.Markdown(f"Up to {checks.MAX_SAMPLES} samples per fit (a full recorded routine, or several episodes of a "
                            "30 fps dataset). Expect one to seven minutes.")
            with gr.Column():
                status = gr.Markdown()
                downloads = gr.File(label="Files", file_count="multiple", interactive=False)
        passport = gr.HTML()

        def switch(choice):
            hub = choice == "Hugging Face dataset"
            return gr.update(visible=hub), gr.update(visible=hub), gr.update(visible=not hub)

        source.change(switch, source, [repo, episode_text, files])
        button.click(fit, [source, repo, episode_text, files, arm], [status, passport, downloads], concurrency_limit=1)
    return demo


if __name__ == "__main__":
    build().queue(max_size=10).launch(server_name="0.0.0.0", server_port=int(os.environ.get("PORT", 7860)))
