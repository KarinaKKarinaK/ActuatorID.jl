"""`actuatorid <command>`: one entry point for every command, and `actuatorid setup`. The actuatorid-* scripts stay."""

import argparse
import importlib
import sys

from . import ui

COMMANDS = {
    "calibrate": ("calibrate", "fit an arm from logs, a recording or a Hugging Face dataset; write its values and models"),
    "check": ("check", "check a dataset or logs for problems a fit cannot fix, before fitting (no Julia)"),
    "passport": ("passport", "fit, then write a page on the arm to keep or share"),
    "drift": ("drift", "has the arm changed since an earlier fit?"),
    "compare": ("compare", "line up a real log with a simulated one: per joint error, lag, zero offset, sign and gain (no Julia)"),
    "compensate": ("feedforward", "commands that make the fitted arm follow a path, in simulation"),
    "export": ("export", "fitted values for Isaac Lab, mjlab and Genesis, and randomization ranges (no Julia)"),
    "lerobot": ("lerobot", "from LeRobot episodes to actuator values for a MuJoCo model"),
    "policy": ("policy", "run the pretrained SO-101 reach policy in MuJoCo or on the arm (dry run unless --go)"),
    "setup": ("cli", "install Julia and compile ActuatorID once, so the first fit starts fast"),
}

EXAMPLES = """examples:
  actuatorid setup
  actuatorid check --hf-dataset user/repo
  actuatorid calibrate --hf-dataset user/repo --model so101
  actuatorid compare real.csv --model my_arm_model.xml"""


def main(argv=None):
    """Command line entry point of `actuatorid`: run `actuatorid <command> [options]`, see `actuatorid --help`.

    Example:

        actuatorid calibrate --hf-dataset user/repo --model so101
    """
    argv = sys.argv[1:] if argv is None else list(argv)
    parser = argparse.ArgumentParser(prog="actuatorid", formatter_class=argparse.RawDescriptionHelpFormatter, epilog=EXAMPLES,
                                     description="Calibrate robot arm actuators from logged motion. Run 'actuatorid <command> --help' for its options.")
    parser.add_argument("--version", action="version", version=f"actuatorid {ui.version()}")
    commands = parser.add_subparsers(dest="command", metavar="<command>", title="commands")
    for name, (_, text) in COMMANDS.items():
        commands.add_parser(name, help=text, add_help=False)
    if not argv:
        parser.print_help()
        return 2
    name = parser.parse_args(argv[:1]).command
    sys.argv, ui.PROG = [f"actuatorid {name}", *argv[1:]], f"actuatorid {name}"
    module = importlib.import_module(f"actuatorid.{COMMANDS[name][0]}")
    return (setup if name == "setup" else module.main)()


@ui.command
def setup(argv=None):
    """Command line entry point of `actuatorid setup` (and `actuatorid-setup`): install Julia and the ActuatorID Julia
    package and compile it, once, with each stage and its time shown.

    Example:

        actuatorid setup            # about a minute with Julia installed (a few more to download it), seconds after
    """
    parser = ui.ArgumentParser(description="Install Julia and compile ActuatorID once, so the first fit starts fast. Needs a network connection.",
                               epilog="examples:\n  actuatorid setup\n  actuatorid setup --verbose", quiet=True, julia=True)
    parser.parse_args(argv)
    ui.header("actuatorid setup")
    ui.start_julia()
    warm_up()
    from .core import jl

    version, threads = str(jl.seval("string(VERSION)")), int(jl.seval("Threads.nthreads()"))
    print(ui.fields([("julia", f"{version}, {threads} threads (PYTHON_JULIACALL_THREADS sets them)"), ("log", str(ui.setup_log())),
                     ("next", "actuatorid calibrate --hf-dataset user/repo --model so101")]))
    return 0


# Python packages `calibrate --hf-dataset` and `passport` load. The first import in a new environment
# takes 15 to 20 s (bytecode and, on macOS, the first check of every new library), so setup pays it.
WARM = ("numpy", "pandas", "pyarrow.parquet", "huggingface_hub", "mujoco")


def warm_up():
    """Import the Python packages the commands use, once, so the first `calibrate` after setup does not wait on them.
    Packages not installed are skipped: they belong to an extra (`actuatorid[lerobot]`, `actuatorid[mujoco]`).

    Example:

        from actuatorid.cli import warm_up

        warm_up()        # loading the Python packages the commands use  done 18 s
    """
    with ui.progress("loading the Python packages the commands use"):
        for name in WARM:
            try:
                importlib.import_module(name)
            except ImportError:
                pass


if __name__ == "__main__":
    raise SystemExit(main())
