"""Write docs/src/python.md, the Python API page, from the docstrings of the actuatorid package.

Reads the source with ast, so nothing is imported and Julia is not started. Run it after
changing a docstring: python3 docs/make_python_api.py
"""

import ast
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PACKAGE = ROOT / "python" / "actuatorid"
OUT = ROOT / "docs" / "src" / "python.md"

MODULES = [
    ("actuatorid.sim", "Fitted values in MuJoCo, no Julia needed."),
    ("actuatorid.core", "Fitting, in Julia through juliacall. `import actuatorid` exposes `load_log`, `fit`, `simulate`, `fit_arm`, `simulate_arm`, `compensate` and the opt-in firmware model (`fit_firmware`, `simulate_firmware`, `save_firmware`, `load_firmware`); Julia starts on first use."),
    ("actuatorid.export", "Isaac Lab, mjlab and Genesis configs and randomization ranges. Command line: `actuatorid-export`."),
    ("actuatorid.lerobot", "LeRobot datasets and calibration files. Command line: `actuatorid-lerobot`."),
    ("actuatorid.calibrate", "Record, fit and write a calibrated model in one command. Command line: `actuatorid-calibrate`."),
    ("actuatorid.check", "Check a dataset before fitting, no Julia needed. Command line: `actuatorid-check`."),
    ("actuatorid.passport", "A one-page report of an arm's fit, to keep or share. Command line: `actuatorid-passport`."),
    ("actuatorid.drift", "Has the arm drifted since an earlier fit? Command line: `actuatorid-drift`."),
    ("actuatorid.compare", "Line up a real log with a simulated one: error, lag, zero offset, sign and gain per joint, no Julia needed. Command line: `actuatorid compare`."),
    ("actuatorid.arms", "Shipped arm descriptions, and any arm's description and start from its MJCF, for `fit_arm` and `--arm`."),
    ("actuatorid.feedforward", "Feedforward commands that make the fitted arm follow a path, in simulation. Command line: `actuatorid compensate`."),
    ("actuatorid.policy", "The pretrained SO-101 reach policy, in MuJoCo and on the arm. Command line: `actuatorid policy`."),
]


def escape(text):
    # outside code, keep $, _ and * literal: Markdown would read them as math and emphasis
    out = []
    for line in text.split("\n"):
        if line.startswith("    "):
            out.append(line)
            continue
        parts = line.split("`")
        for i in range(0, len(parts), 2):
            for char in "\\$_*":
                parts[i] = parts[i].replace(char, "\\" + char)
        out.append("`".join(parts))
    return "\n".join(out)


def signature(node, source):
    if isinstance(node, ast.ClassDef):
        init = next((n for n in node.body if isinstance(n, ast.FunctionDef) and n.name == "__init__"), None)
        args = ast.unparse(init.args).removeprefix("self, ").removeprefix("self") if init else ""
        return f"class {node.name}({args})"
    return f"def {node.name}({ast.unparse(node.args)})"


def page():
    lines = [
        "# Python API",
        "",
        "Generated from the docstrings by `docs/make_python_api.py`. Install with",
        "`pip install actuatorid`. Examples with `>>>` are checked with doctest; the others need",
        "a model file, a dataset, an arm or Julia.",
        "",
    ]
    for module, about in MODULES:
        path = PACKAGE / (module.split(".")[1] + ".py")
        source = path.read_text()
        tree = ast.parse(source)
        lines += [f"## `{module}`", "", about, ""]
        for node in tree.body:
            if not isinstance(node, (ast.FunctionDef, ast.ClassDef)) or node.name.startswith("_"):
                continue
            doc = ast.get_docstring(node)
            if not doc:
                raise SystemExit(f"{path.name}: {node.name} has no docstring")
            lines += [f"### `{module}.{node.name}`", "", "```python", signature(node, source), "```", "", escape(doc), ""]
    return "\n".join(lines).rstrip() + "\n"


if __name__ == "__main__":
    OUT.write_text(page())
    print(f"wrote {OUT.relative_to(ROOT)}")
