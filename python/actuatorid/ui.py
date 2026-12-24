"""Terminal output shared by the actuatorid commands. Plain Python, standard library only.

Results go to stdout, progress, notes and errors to stderr, so `actuatorid-check logs/*.csv > report.txt`
keeps only the report. Colour is used on a terminal only, never with NO_COLOR set; FORCE_COLOR turns it on
anywhere (for CI logs).

    from actuatorid import ui

    print(ui.table(["joint", "fitted", "kp"], [["elbow_flex", ui.mrad(0.0091), "18.5"]], units=["", "mrad", "N m/rad"]))
    with ui.progress("fitting 3 logs"):      # a spinner and the elapsed time on stderr, on a terminal only
        ...
    ui.fail("no such file: a.csv", hint="check the path")   # error: and hint: lines, exit 2
"""

import argparse
import os
import re
import sys
import threading
import time
import traceback

ISSUES = "https://github.com/KarinaKKarinaK/ActuatorID.jl/issues"
QUIET = False

_ANSI = re.compile(r"\x1b\[[0-9;]*m")
_CODES = {"bold": "1", "dim": "2", "red": "31", "green": "32", "yellow": "33", "cyan": "36"}
_MARKS = {"ok": "green", "warn": "yellow", "fail": "red", "drift": "red", "n/a": "dim"}


def version():
    """The installed actuatorid version, or "dev" when run from a source tree without installing."""
    try:
        from importlib.metadata import version as installed

        return installed("actuatorid")
    except Exception:
        return "dev"


def color(stream=None):
    """True if `stream` (default stdout) gets ANSI colour: FORCE_COLOR set, or a terminal without NO_COLOR.

    Example:

        from actuatorid import ui

        ui.color()        # False when piped (actuatorid-check ... | less) or with NO_COLOR=1
    """
    if os.environ.get("NO_COLOR"):
        return False
    if os.environ.get("FORCE_COLOR", "0") not in ("", "0"):
        return True
    stream = stream or sys.stdout
    return bool(getattr(stream, "isatty", lambda: False)()) and os.environ.get("TERM") != "dumb"


def style(text, *names, stream=None):
    """`text` in the named styles (bold, dim, red, green, yellow, cyan) when `stream` gets colour, else as it is."""
    if not names or not color(stream):
        return text
    return f"\x1b[{';'.join(_CODES[n] for n in names)}m{text}\x1b[0m"


def mark(status, stream=None):
    """A status word in lower case, coloured: ok green, warn yellow, fail and drift red, n/a dim.

    Example:

        >>> mark("WARN")
        'warn'
    """
    word = status.lower()
    return style(word, _MARKS.get(word, ""), stream=stream) if word in _MARKS else word


def width(text):
    """Length of `text` as shown, ANSI codes left out."""
    return len(_ANSI.sub("", text))


def mrad(radians):
    """An error in radians as mrad with one decimal: mrad(0.0091) == "9.1"."""
    return f"{1000 * radians:.1f}"


def ms(seconds):
    """A time in seconds as whole ms: ms(0.0234) == "23"."""
    return f"{1000 * seconds:.0f}"


def num(value, fmt="{:.1f}"):
    """`value` formatted, or "" for None and NaN (a value that is not there)."""
    return "" if value is None or value != value else fmt.format(value)


def _numeric(cell):
    return bool(re.fullmatch(r"[-+]?(\d+(\.\d*)?|\.\d+)(e[-+]?\d+)?%?", _ANSI.sub("", cell).strip()))


def table(headers, rows, units=None, footer=None, stream=None, indent=2):
    """Rows as an aligned text table: a header, a units line when `units` has any, a rule, the rows, then
    `footer` rows (such as a total) under a second rule. Columns of numbers are right-aligned.

    Example:

        >>> print(table(["joint", "fitted"], [["elbow_flex", "9.1"], ["gripper", "12.4"]], units=["", "mrad"]))
          joint       fitted
                        mrad
          ----------  ------
          elbow_flex     9.1
          gripper       12.4
    """
    body = [[str(c) for c in row] for row in rows]
    tail = [[str(c) for c in row] for row in footer or []]
    heads = [[str(h) for h in headers]] + ([[u or "" for u in units]] if units and any(units) else [])
    every = heads + body + tail
    sizes = [max(width(row[i]) for row in every) for i in range(len(headers))]
    right = [i > 0 and any(r[i] for r in body + tail) and all(_numeric(r[i]) for r in body + tail if r[i]) for i in range(len(headers))]

    def line(cells, dim=False):
        out = []
        for i, cell in enumerate(cells):
            pad = " " * (sizes[i] - width(cell))
            out.append(pad + cell if right[i] else cell + pad)
        text = (" " * indent + "  ".join(out)).rstrip()
        return style(text, "dim", stream=stream) if dim else text

    rule = " " * indent + "  ".join("-" * s for s in sizes)
    lines = [line(heads[0])] + [line(h, dim=True) for h in heads[1:]] + [rule] + [line(r) for r in body]
    if tail:
        lines += [rule] + [line(r) for r in tail]
    return "\n".join(lines)


def section(title, stream=None):
    """A section title, bold on a terminal, after a blank line."""
    return "\n" + style(title, "bold", stream=stream)


def fields(pairs, indent=2):
    """(label, text) pairs as aligned lines, for a summary block; pairs with an empty text are left out.

    Example:

        >>> print(fields([("wrote", "my_arm.toml"), ("next", "actuatorid-passport ...")]))
          wrote  my_arm.toml
          next   actuatorid-passport ...
    """
    pairs = [(k, v) for k, v in pairs if v]
    size = max((len(k) for k, _ in pairs), default=0)
    out = []
    for label, text in pairs:
        first, *rest = str(text).split("\n")
        out.append(f"{' ' * indent}{label:<{size}}  {first}")
        out += [" " * (indent + size + 2) + more for more in rest]
    return "\n".join(out)


def header(command):
    """One line on stderr at the start of a long command: its name and the actuatorid version."""
    info(style(f"{command} {version()}", "bold", stream=sys.stderr))


def info(text):
    """A progress or log line on stderr; nothing with --quiet."""
    if not QUIET:
        print(text, file=sys.stderr, flush=True)


def note(text):
    """A note on stderr, "note:" in front; nothing with --quiet."""
    info(f"{style('note:', 'cyan', stream=sys.stderr)} {text}")


def warn(text):
    """A warning on stderr, shown with --quiet too."""
    print(f"{style('warning:', 'yellow', 'bold', stream=sys.stderr)} {text}", file=sys.stderr, flush=True)


class UserError(Exception):
    """A mistake in the input (a missing file, flags that do not go together): one line, no traceback, exit 2."""

    def __init__(self, message, hint=None):
        super().__init__(message)
        self.hint = hint


def problem(error):
    """(message, hint) for an exception met while reading the user's files: a missing file reads "a.csv: no such file".

    Example:

        >>> problem(FileNotFoundError(2, "No such file or directory", "a.csv"))
        ('a.csv: no such file', 'check the path')
    """
    kinds = {FileNotFoundError: "no such file", IsADirectoryError: "is a folder, not a file", NotADirectoryError: "not a folder",
             PermissionError: "permission denied"}
    if type(error) in kinds:
        return (f"{error.filename}: {kinds[type(error)]}" if error.filename else str(error)), "check the path"
    return str(error), None


def fail(message, hint=None, code=2):
    """Print `error: message` and `hint: hint` on stderr and exit with `code` (2, a usage error, by default)."""
    print(f"{style('error:', 'red', 'bold', stream=sys.stderr)} {message}", file=sys.stderr)
    if hint:
        print(f"{style('hint:', 'cyan', stream=sys.stderr)} {hint}", file=sys.stderr)
    raise SystemExit(code)


class ArgumentParser(argparse.ArgumentParser):
    """argparse with the commands' conventions: examples kept as written in the epilog, a global --quiet when
    asked for, and usage errors as one `error:` line and a hint, exit 2."""

    def __init__(self, *args, quiet=False, **kwargs):
        kwargs.setdefault("formatter_class", argparse.RawDescriptionHelpFormatter)
        super().__init__(*args, **kwargs)
        if quiet:
            self.add_argument("-q", "--quiet", action="store_true", help="print the results only: no progress, notes or header")

    def parse_args(self, args=None, namespace=None):
        global QUIET
        parsed = super().parse_args(args, namespace)
        QUIET = bool(getattr(parsed, "quiet", False))
        return parsed

    def error(self, message, hint=None):
        fail(message, hint or f"see '{self.prog} --help'")


def command(main):
    """Wrap a command's `main(argv)`: a UserError or a missing file ends in one `error:` line and exit 2, Ctrl-C in
    exit 130, and anything else in its traceback and a line on where to report it (exit 1)."""

    def run(*args, **kwargs):
        try:
            return main(*args, **kwargs)
        except UserError as error:
            fail(str(error), error.hint)
        except (FileNotFoundError, IsADirectoryError, NotADirectoryError, PermissionError) as error:
            fail(*problem(error))
        except KeyboardInterrupt:
            print("\nerror: interrupted", file=sys.stderr)
            raise SystemExit(130)
        except Exception:
            traceback.print_exc()
            print(f"\nThis is a bug in actuatorid {version()}. Please report it with the output above: {ISSUES}", file=sys.stderr)
            raise SystemExit(1)

    run.__doc__, run.__name__, run.__wrapped__ = main.__doc__, main.__name__, main
    return run


class progress:
    """A context manager: a spinner, `text` and the elapsed time on stderr while the block runs, on a terminal only,
    then one line with the time taken (left out with --quiet).

    Example:

        from actuatorid import ui

        with ui.progress("fitting 3 logs"):
            result = actuatorid.fit_arm(...)
        # stderr: "fitting 3 logs: done in 41.2 s"
    """

    FRAMES = "|/-\\"

    def __init__(self, text, done="done"):
        self.text, self.done = text, done
        self.live = not QUIET and bool(getattr(sys.stderr, "isatty", lambda: False)())
        self._stop = threading.Event()

    def _spin(self):
        i = 0
        while not self._stop.wait(0.1):
            elapsed = time.monotonic() - self.start
            sys.stderr.write(f"\r{self.FRAMES[i % 4]} {self.text}  {elapsed:.0f} s\x1b[K")
            sys.stderr.flush()
            i += 1

    def __enter__(self):
        self.start = time.monotonic()
        if self.live:
            self._thread = threading.Thread(target=self._spin, daemon=True)
            self._thread.start()
        return self

    def __exit__(self, kind, *_):
        if self.live:
            self._stop.set()
            self._thread.join()
            sys.stderr.write("\r\x1b[K")
            sys.stderr.flush()
        if kind is None:
            info(f"{self.text}: {self.done} in {time.monotonic() - self.start:.1f} s")
        return False


def start_julia():
    """Start Julia through juliacall under a spinner, its setup messages (juliapkg prints them) sent to stderr so that
    stdout keeps only the results. Does nothing once Julia runs."""
    if "actuatorid.core" in sys.modules:
        return
    import contextlib

    with progress("starting Julia", done="ready"), contextlib.redirect_stdout(sys.stderr):
        from . import core  # noqa: F401
