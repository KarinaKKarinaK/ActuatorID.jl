"""Fitted values per servo model and arm role, for when there is no arm to calibrate. Plain Python.

    from actuatorid import library
    values = library.get("sts3215", role="follower")      # joint name: values, as load_values returns
    library.entries()                                     # ["sts3215-community", "sts3215-follower", ...]

Each entry is a values file as `actuatorid-calibrate` writes it, with a `[metadata]` table
(servo, role, arm, firmware ramp, date, source file, held-out error). Any function or command
that takes a values file also takes "library:sts3215-follower":

    actuatorid-export isaaclab library:sts3215-follower --dt 0.005 > so101_actuators.py

Follower and leader are measured on one arm of each kind; "sts3215-community" is the median of
fits of public SO-100/SO-101 datasets (benchmark/community_library.py), "koch-community" the same for
public Koch v1.1 datasets, Koch joint names (benchmark/koch_library.py). A close start for
another arm, not a fit of it. The "-noramp" entries are fitted on the same logs with no firmware
ramp, for simulators that cannot add one (validation/menagerie_plain.py).
"""

import tomllib
from pathlib import Path

LIBRARY = Path(__file__).parent / "library"
PREFIX = "library:"


def entries():
    """Names of the entries, "<servo>-<role>"."""
    return sorted(f.stem for f in LIBRARY.glob("*.toml"))


def path(name):
    """File of an entry, by name ("sts3215-follower") or with the "library:" prefix."""
    name = name.removeprefix(PREFIX)
    if name not in entries():
        raise ValueError(f"no library entry {name!r}; there are: {', '.join(entries())}")
    return LIBRARY / f"{name}.toml"


def metadata(servo, role="follower"):
    """The `[metadata]` table of an entry."""
    with open(path(f"{servo}-{role}"), "rb") as file:
        return tomllib.load(file)["metadata"]


def get(servo, role="follower"):
    """Fitted values of a servo model in an arm role, per joint name, as `actuatorid.load_values` returns them."""
    from .sim import load_values

    return load_values(path(f"{servo.lower()}-{role}"))
