"""Terminal output shared by the actuatorid commands. Plain Python, standard library only.

Results go to stdout, progress, notes and errors to stderr, so `actuatorid-check logs/*.csv > report.txt`
keeps only the report. Colour is used on a terminal only, never with NO_COLOR set; FORCE_COLOR turns it on
anywhere (for CI logs).

    from actuatorid import ui

    print(ui.table(["joint", "fitted", "kp"], [["elbow_flex", ui.mrad(0.0091), "18.5"]], units=["", "mrad", "N m/rad"]))
    with ui.progress("fitting 3 logs"):      # a spinner and the elapsed time on stderr, on a terminal only
        ...
    ui.fail("no such file: a.csv", hint="check the path")   # error: and hint: lines, exit 2

Third-party output (Hugging Face download bars, Julia's package manager) goes to a log file in the user
cache, see `quiet_output`; --verbose on the commands that use Julia shows it as it happens.
"""

import argparse
import contextlib
import os
import re
import sys
import threading
import time
import traceback

ISSUES = "https://github.com/KarinaKKarinaK/ActuatorID.jl/issues"
QUIET = False
VERBOSE = False
PROG = None  # set by `actuatorid <command>`: the name its parser shows
clock = time.monotonic  # the tests swap in a fake clock
_TERMINAL = None  # the real stderr while quiet_output sends file descriptors 1 and 2 to a log
WIDTH = 50  # column where a step's status starts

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


def _err():
    """Where progress and notes go: stderr, or the terminal saved by quiet_output while it runs."""
    return _TERMINAL or sys.stderr


def header(command):
    """One line on stderr at the start of a long command: its name and the actuatorid version."""
    info(style(f"{command} {version()}", "bold", stream=_err()))


def info(text):
    """A progress or log line on stderr; nothing with --quiet."""
    if not QUIET:
        print(text, file=_err(), flush=True)


def labelled(label, text, size=12):
    """A `label  text` line for stderr, the labels of a command lined up: labelled("units", "degrees")."""
    return f"{label:<{size}}  {text}"


def note(text):
    """A note on stderr, "note:" in front; nothing with --quiet."""
    info(f"{style('note:', 'cyan', stream=_err())} {text}")


def warn(text):
    """A warning on stderr, shown with --quiet too."""
    print(f"{style('warning:', 'yellow', 'bold', stream=_err())} {text}", file=_err(), flush=True)


def elapsed(seconds):
    """A duration as shown after a step: elapsed(0.84) == "0.8 s", elapsed(41.2) == "41 s", elapsed(125) == "2 min 5 s"."""
    if seconds < 10:
        return f"{seconds:.1f} s"
    if seconds < 120:
        return f"{seconds:.0f} s"
    return f"{int(seconds // 60)} min {seconds % 60:.0f} s"


def not_pinned(value, error, text):
    """`text` for a value with a finite standard error, else "not pinned" (dim): the logs do not fix that value."""
    return text if error == error and error != float("inf") else style("not pinned", "dim")


def cache_dir():
    """Folder for downloads and logs: $XDG_CACHE_HOME/actuatorid, by default ~/.cache/actuatorid."""
    from pathlib import Path

    return Path(os.environ.get("XDG_CACHE_HOME") or "~/.cache").expanduser() / "actuatorid"


@contextlib.contextmanager
def quiet_output(path):
    """Send everything written to file descriptors 1 and 2 (Python, Julia, subprocesses) to the file `path`, appended,
    while our own progress lines still reach the terminal. Does nothing with --verbose or inside another quiet_output.

    Example:

        from actuatorid import ui

        with ui.quiet_output(ui.cache_dir() / "julia-setup.log"):
            import juliacall                      # its setup output lands in the log
    """
    global _TERMINAL
    if VERBOSE or _TERMINAL is not None:
        yield
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    sys.stdout.flush()
    sys.stderr.flush()
    saved = os.dup(1), os.dup(2)
    with open(path, "ab") as log:
        os.dup2(log.fileno(), 1)
        os.dup2(log.fileno(), 2)
    try:  # our own lines go where stderr went: the terminal, or a stream a caller put in its place
        real = sys.stderr.fileno() == 2
    except (AttributeError, OSError, ValueError):
        real = False
    _TERMINAL = os.fdopen(os.dup(saved[1]), "w", buffering=1) if real else sys.stderr
    try:
        yield
    finally:
        sys.stdout.flush()
        sys.stderr.flush()
        for fd, old in zip((1, 2), saved):
            os.dup2(old, fd)
            os.close(old)
        if _TERMINAL is not sys.stderr:
            _TERMINAL.close()
        _TERMINAL = None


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

    def __init__(self, *args, quiet=False, julia=False, **kwargs):
        kwargs.setdefault("formatter_class", argparse.RawDescriptionHelpFormatter)
        if PROG:
            kwargs.setdefault("prog", PROG)
        super().__init__(*args, **kwargs)
        if quiet:
            self.add_argument("-q", "--quiet", action="store_true", help="print the results only: no progress, notes or header")
        if julia:
            self.add_argument("--verbose", action="store_true", help="show the raw output of Julia's setup and of downloads "
                              f"(otherwise kept in ~/.cache/actuatorid)")

    def parse_args(self, args=None, namespace=None):
        global QUIET, VERBOSE
        parsed = super().parse_args(args, namespace)
        QUIET = bool(getattr(parsed, "quiet", False))
        VERBOSE = bool(getattr(parsed, "verbose", False))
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
    then one line with the status and the time taken (left out with --quiet). `next(text)` ends one step and starts
    the next, `rename(text)` changes the text of this one; `done` and `detail` may be set inside the block.

    Example:

        from actuatorid import ui

        with ui.progress("fitting 3 logs"):
            result = actuatorid.fit_arm(...)
        # stderr: "fitting 3 logs        done 41 s"
    """

    FRAMES = "|/-\\"

    def __init__(self, text, done="done"):
        self.text, self.done, self.detail = text, done, None
        self.live = not QUIET and bool(getattr(_err(), "isatty", lambda: False)())
        self._stop = threading.Event()
        self._lock = threading.Lock()

    def _spin(self):
        i = 0
        while not self._stop.wait(0.1):
            with self._lock:
                _err().write(f"\r{self.FRAMES[i % 4]} {self.text}  {elapsed(clock() - self.start)}\x1b[K")
                _err().flush()
            i += 1

    def line(self):
        """The closing line of the current step: text, then from column WIDTH the status, details and time."""
        tail = ", ".join(filter(None, [self.detail, elapsed(clock() - self.start)]))
        if self.done == "done":
            return f"{self.text:<{WIDTH}}  {style('done', 'green', stream=_err())} {tail}"
        return f"{self.text:<{WIDTH}}  {self.done}, {tail}"

    def _print(self):
        with self._lock:
            if self.live:
                _err().write("\r\x1b[K")
            info(self.line())

    def next(self, text):
        """End this step with its line and start the step `text`."""
        self._print()
        self.text, self.done, self.detail, self.start = text, "done", None, clock()

    def rename(self, text):
        """Show this step as `text` from now on, its time kept."""
        self.text = text

    def __enter__(self):
        self.start = clock()
        if self.live:
            self._thread = threading.Thread(target=self._spin, daemon=True)
            self._thread.start()
        return self

    def __exit__(self, kind, *_):
        if self.live:
            self._stop.set()
            self._thread.join()
            _err().write("\r\x1b[K")
            _err().flush()
        if kind is None:
            info(self.line())
        elif kind is not KeyboardInterrupt:
            info(f"{self.text:<{WIDTH}}  {style('failed', 'red', stream=_err())}, {elapsed(clock() - self.start)}")
        return False


# Lines of juliapkg and Pkg in the setup log that start a stage of the first run, and what the stage is called
SETUP_STAGES = ((("Downloading Julia", "Installing Julia"), "setting up Julia (first run only, about 2 minutes)"),
                (("Installing packages",), "installing and compiling packages (first run only)"))


def setup_log():
    """The log of Julia's setup and start: ~/.cache/actuatorid/julia-setup.log."""
    return cache_dir() / "julia-setup.log"


def start_julia():
    """Start Julia through juliacall, its setup output (juliapkg, Pkg, precompilation) kept in `setup_log()` and shown
    as stages with their time instead; with --verbose the raw output goes to stderr. Does nothing once Julia runs.

    Example:

        from actuatorid import ui

        ui.start_julia()
        # first run:  setting up Julia (first run only, about 2 minutes)  done 41 s
        #             installing and compiling packages (first run only)  done 2 min 42 s ...
        # later runs: starting Julia                                       done 6.1 s
    """
    if "actuatorid.core" in sys.modules:
        return
    if VERBOSE:
        with progress("starting Julia"), contextlib.redirect_stdout(sys.stderr):
            from . import core  # noqa: F401
        return
    log = setup_log()
    log.parent.mkdir(parents=True, exist_ok=True)
    log.write_bytes(b"")
    seen, stop = [], threading.Event()
    try:
        with quiet_output(log), progress("starting Julia") as step:
            def look():
                text = log.read_text(errors="replace")
                for markers, stage in SETUP_STAGES:
                    if any(m in text for m in markers) and stage not in seen:
                        (step.next if seen else step.rename)(stage)
                        seen.append(stage)

            def watch():
                while not stop.wait(0.2):
                    look()

            watcher = threading.Thread(target=watch, daemon=True)
            watcher.start()
            try:
                import juliapkg

                juliapkg.resolve()
                look()
                if seen:
                    step.next("loading ActuatorID")
                from . import core  # noqa: F401
            finally:
                stop.set()
                watcher.join()
    except Exception as error:
        first = (str(error).strip().splitlines() or [type(error).__name__])[0]
        fail(f"Julia did not start: {first}", f"the full output is in {log}; run again with --verbose to see it as it happens", code=1)
