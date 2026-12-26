"""Official MuJoCo models of the arms, downloaded once into the user cache, for --model and --compare.

    actuatorid calibrate --hf-dataset user/repo --model so101

so101 is Simulation/SO101/so101_new_calib.xml and its meshes from TheRobotStudio/SO-ARM100 (Apache-2.0),
pinned to one commit, in ~/.cache/actuatorid/models. Only so101 is offered: no licensed model with the joint
names of our so100 and koch arm files was found. A path to a model file works as before.
"""

import re
import urllib.request

from . import ui

MODELS = {
    "so101": {"repo": "TheRobotStudio/SO-ARM100", "commit": "141aea7bcac2744d92998e30268c413202a56f96",
              "folder": "Simulation/SO101", "file": "so101_new_calib.xml", "license": "Apache-2.0"},
}


def _get(url):
    with urllib.request.urlopen(url, timeout=60) as response:
        return response.read()


def resolve(model):
    """`model` as a file path: a name in MODELS is downloaded once (see fetch), anything else is returned as it is.

    Example:

        >>> from actuatorid.models import resolve
        >>> resolve("my_model.xml")
        'my_model.xml'
    """
    return str(fetch(model)) if model in MODELS else model


def fetch(name):
    """Path of the cached model `name`, downloaded with its meshes on first use, one line on stderr either way."""
    spec = MODELS[name]
    root = ui.cache_dir() / "models" / f"{name}-{spec['commit'][:7]}"
    xml = root / spec["file"]
    if (root / ".complete").exists():
        ui.info(f"model {name} ({spec['repo']}, {spec['license']})  cached")
        return xml
    with ui.progress(f"downloading model {name} ({spec['repo']}, {spec['license']})") as step:
        base = f"https://raw.githubusercontent.com/{spec['repo']}/{spec['commit']}/{spec['folder']}/"
        try:
            text = _get(base + spec["file"]).decode()
            meshdir = (re.search(r'meshdir="([^"]*)"', text) or [None, ""])[1].strip("/")
            files = sorted(set(re.findall(r'<mesh\b[^>]*\bfile="([^"]+)"', text)))
            size = len(text)
            for file in files:
                data = _get(base + (f"{meshdir}/" if meshdir else "") + file)
                path = root / meshdir / file
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_bytes(data)
                size += len(data)
        except OSError as error:
            raise ui.UserError(f"could not download the {name} model: {error}",
                               f"check the connection, or pass a model file: --model path/to/{spec['file']}") from error
        root.mkdir(parents=True, exist_ok=True)
        xml.write_text(text)
        (root / ".complete").write_text(spec["commit"])
        step.detail = f"{len(files) + 1} files, {size / 1e6:.1f} MB"
    return xml


def mesh_folder(model):
    """The absolute mesh folder of a cached model file, or None for a file of the user's own (its meshes stay relative)."""
    from pathlib import Path

    path = Path(model).resolve()
    if ui.cache_dir().resolve() / "models" not in path.parents:
        return None
    text = path.read_text()
    found = re.search(r'meshdir="([^"]*)"', text)
    return str(path.parent / found[1]) if found else None
