"""Record the logs a fit needs from a Feetech STS arm (SO-100, SO-101), straight from its USB port.

    actuatorid-calibrate --record /dev/ttyACM0 --out my_arm      # records, then fits

The arm moves around three poses, random moves and small steps at each and big steps at two of
them, all joints at once, then one more random move to test the fit on: ten logs, two to three
minutes of motion. On our two SO-101s six logs over three poses beat three logs at one pose by 13
to 31%; the small steps show the friction that big ones hide. Big steps at the high pose cost 0.1
to 0.15 mrad on held-out logs of both arms, so that pose gets a second random move instead.

Each log is a CSV with t, command_<joint> and angle_<joint>, angles in radians from the
model's zero (count `zero` of each servo, 2048 by default: the middle of a servo calibrated
by LeRobot).

Safety: every pose and move is kept inside the position limits stored in each servo, a
joint that is held back or a motor at 55 °C stops the recording, and the arm always goes back slowly to where
it was and is switched off at the end, also after an error or Ctrl-C. Stay next to the arm.
Needs pyserial: pip install "actuatorid[arm]".

STATUS: run on a real SO-101 follower (hardware/results/so101_one_command.md), and checked
against a simulated servo bus that loses joints and answers (python/test_record.py).

Dynamixel X-series arms (Koch v1.1): `servos="dynamixel"`, see actuatorid.dynamixel. The same
plan and safety checks; the limits are the Min and Max Position Limit registers LeRobot's
calibration writes, and each servo's firmware profile is kept in servos.csv. Not run on hardware.

With a LeRobot calibration (`calibration=`, see actuatorid.lerobot.read_calibration) the servo
ids come from it, and every servo's stored limits must match its range_min and range_max, as
LeRobot writes them on connecting: a mismatch means another arm or an older calibration.
"""

import math
import random
import signal as interrupts
import time
from pathlib import Path

from .dynamixel import Dynamixel

COUNTS_PER_TURN = 4096
TO_RAD = 2 * math.pi / COUNTS_PER_TURN
MIN_LIMIT, MAX_LIMIT, TORQUE_ENABLE, ACCELERATION, GOAL_POSITION, PRESENT_POSITION = 9, 11, 40, 41, 42, 56  # register addresses
TEMPERATURE, TOO_HOT = 63, 55  # °C; the servos switch themselves off at 70, and drop the arm
READ, WRITE, SYNC_READ, SYNC_WRITE, EVERYONE = 2, 3, 0x82, 0x83, 0xFE

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
ZERO = [2048, 2048, 2048, 2048, 2048, 1426]  # count at the SO-101 model's zero angle, LeRobot calibration
# servo: count, in the order the servos go to the pose (the elbow up first, down last)
POSES = {
    "mid": [(3, 2500), (2, 1400), (1, 2047), (4, 2047), (5, 2047), (6, 2047)],
    "high": [(3, 2200), (2, 1700), (1, 2047), (4, 2047), (5, 2047), (6, 2047)],
    "side": [(3, 2500), (2, 1400), (1, 2500), (4, 2300), (5, 2047), (6, 2047)],
}
# (pose, move, amplitude in rad, seconds); the last one is kept out of the fit
PLAN = [("mid", "steps", 0.3, 10), ("mid", "random1", 0.25, 15), ("mid", "small", 0.1, 10),
        ("high", "random3", 0.25, 10), ("high", "random1", 0.25, 15), ("high", "small", 0.1, 10),
        ("side", "steps", 0.3, 10), ("side", "random1", 0.25, 15), ("side", "small", 0.1, 10), ("mid", "random2", 0.25, 15)]
# one pose, under a minute of motion, for a drift check against an earlier fit (actuatorid-calibrate --quick --compare)
QUICK = [("mid", "steps", 0.3, 10), ("mid", "random1", 0.25, 15), ("mid", "small", 0.1, 10), ("mid", "random2", 0.25, 15)]


def port_list(comports=None):
    """The serial ports found, with what they say they are, as one line for a hint; nothing is opened.

    Example:

        >>> from types import SimpleNamespace as Port
        >>> port_list(lambda: [Port(device="/dev/ttyACM0", description="USB Single Serial")])
        'ports found: /dev/ttyACM0 (USB Single Serial)'
    """
    if comports is None:
        try:
            from serial.tools.list_ports import comports
        except ImportError:
            return "pyserial is missing to list the ports: pip install 'actuatorid[arm]'"
    found = [f"{p.device} ({p.description})" if p.description and p.description != "n/a" else p.device for p in comports()]
    return f"ports found: {', '.join(found)}" if found else "no serial ports found: is the arm plugged in over USB and powered?"


def packet(servo, instruction, params=b""):
    body = bytes([servo, len(params) + 2, instruction]) + params
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


def _reply(port, servo, count):
    frame = port.read(6 + count)
    if len(frame) < 6 + count or frame[:2] != b"\xff\xff" or frame[2] != servo or (~sum(frame[2:-1])) & 0xFF != frame[-1]:
        return None
    return frame[5 : 5 + count]


def read_register(port, servo, address, size=2):
    port.reset_input_buffer()
    port.write(packet(servo, READ, bytes([address, size])))
    data = _reply(port, servo, size)
    return None if data is None else int.from_bytes(data, "little")


def write_register(port, servo, address, value, size):
    port.reset_input_buffer()
    port.write(packet(servo, WRITE, bytes([address]) + value.to_bytes(size, "little")))
    _reply(port, servo, 0)


def read_positions(port, servos):
    """All positions from one request; None for a servo whose answer is missing or damaged."""
    port.reset_input_buffer()
    port.write(packet(EVERYONE, SYNC_READ, bytes([PRESENT_POSITION, 2, *servos])))
    frames = port.read(8 * len(servos))
    result = []
    for i, servo in enumerate(servos):
        frame = frames[8 * i : 8 * i + 8]
        good = len(frame) == 8 and frame[:3] == bytes([0xFF, 0xFF, servo]) and (~sum(frame[2:7])) & 0xFF == frame[7]
        result.append(int.from_bytes(frame[5:7], "little") if good else None)
    return result


def read_states(port, servos):
    """Position, then speed (rad/s), load (fraction of full drive, -1 to 1), volts, amps and temperature (C)
    of every servo from one request; None for a servo whose answer is missing or damaged."""
    port.reset_input_buffer()
    port.write(packet(EVERYONE, SYNC_READ, bytes([PRESENT_POSITION, 15, *servos])))
    frames = port.read(21 * len(servos))
    result = []
    for i, servo in enumerate(servos):
        frame = frames[21 * i : 21 * i + 21]
        if not (len(frame) == 21 and frame[:3] == bytes([0xFF, 0xFF, servo]) and (~sum(frame[2:20])) & 0xFF == frame[20]):
            result.append(None)
            continue
        data = frame[5:20]
        signed = lambda low, bit: (-1 if data[low + 1] & (1 << (bit - 8)) else 1) * (int.from_bytes(data[low : low + 2], "little") & ((1 << bit) - 1))
        result.append((int.from_bytes(data[0:2], "little"), signed(2, 15) * TO_RAD, signed(4, 10) / 1000, data[6] / 10, signed(13, 15) * 0.0065, data[7]))
    return result


def write_goals(port, servos, goals):
    data = b"".join(bytes([s]) + int(g).to_bytes(2, "little") for s, g in zip(servos, goals))
    port.write(packet(EVERYONE, SYNC_WRITE, bytes([GOAL_POSITION, 2]) + data))


class Feetech:
    """Feetech STS servos (SO-100, SO-101) for `Arm`."""

    name, baud = "feetech", 1_000_000
    registers = {"min": (MIN_LIMIT, 2), "max": (MAX_LIMIT, 2), "torque": (TORQUE_ENABLE, 1), "goal": (GOAL_POSITION, 2), "temperature": (TEMPERATURE, 1)}
    read_positions = staticmethod(read_positions)
    read_states = staticmethod(read_states)
    write_goals = staticmethod(write_goals)

    def read(self, port, servo, what):
        return read_register(port, servo, *self.registers[what])

    def write(self, port, servo, what, value):
        address, size = self.registers[what]
        write_register(port, servo, address, value, size)

    def power_on(self, port, servo):
        write_register(port, servo, ACCELERATION, 254, 1)  # as LeRobot sets it; lost at every power cycle

    def settings(self, port, servos):
        return []  # nothing more to check or keep


def steps_signal(duration, amplitude, shift):
    """Four steps, then a sine sweep, as `test_signal` in the Julia package; shifted per joint."""
    def command(now):
        s = (now + shift) % duration
        half = duration / 2
        if s < half:
            return amplitude * (0.0, 1.0, -0.5, 0.5)[min(3, int(4 * s / half))]
        s -= half
        return amplitude / 2 * math.sin(2 * math.pi * (0.2 * s + 2.8 * s**2 / (2 * half)))
    return command


def random_signal(duration, amplitude, seed):
    """Steps to random angles, each held 0.3 to 1.2 s."""
    draw = random.Random(seed)
    times, targets, now = [0.0], [0.0], 0.5
    while now < duration:
        times.append(now)
        targets.append(draw.uniform(-amplitude, amplitude))
        now += draw.uniform(0.3, 1.2)
    return lambda t: targets[max(i for i, start in enumerate(times) if start <= t)]


def find(port, servo, tries=10, bus=None):
    """Position of one servo, asked again if an answer is lost. Never guessed: a move that starts
    from a wrong position would be a jump."""
    for _ in range(tries):
        position = (bus or Feetech).read_positions(port, [servo])[0]
        if position is not None:
            return position
    raise RuntimeError(f"servo {servo} has stopped answering: unplug the USB cable and plug it in again, and check the arm's power")


class Arm:
    """The servos of one arm on one serial port. Use as a context manager: on leaving, every
    powered servo goes back to where it was and is switched off."""

    def __init__(self, port, servos=(1, 2, 3, 4, 5, 6), bus=None, expected=None):
        self.port, self.servos, self.powered, self.home, self.bus = port, list(servos), [], {}, bus or Feetech()
        start = self.bus.read_positions(port, self.servos)
        if None in start:
            raise RuntimeError(f"no answer from servo {self.servos[start.index(None)]}: check the power supply of the arm")
        if any(self.bus.read(port, s, "torque") for s in self.servos):  # it would be let go in mid air at the end
            raise RuntimeError("the arm's motors are already on, so its resting pose is not known: support the arm, "
                               "switch its power off and on, lay it down and start again")
        self.home = dict(zip(self.servos, start))
        self.settings = self.bus.settings(port, self.servos)
        self.limits = {}
        for servo in self.servos:
            low, high = self.bus.read(port, servo, "min"), self.bus.read(port, servo, "max")
            if low is None or high is None or not low < high:
                raise RuntimeError(f"cannot read the position limits of servo {servo}")
            if expected and expected[servo] != (low, high):
                raise RuntimeError(f"servo {servo} stores limits {low} to {high}, the LeRobot calibration has {expected[servo][0]} to "
                                   f"{expected[servo][1]}: check --lerobot-id, or connect the arm with LeRobot once to write its calibration")
            self.limits[servo] = (low, high)

    def clamp(self, servo, count, margin=0):
        low, high = self.limits[servo]
        return max(low + margin, min(high - margin, count))

    def travel(self, servo, target, speed=0.3):
        """Move one servo slowly to `target`, giving up if it is held back on the way."""
        origin = find(self.port, servo, bus=self.bus)
        steps = max(1, round(abs(target - origin) * TO_RAD / speed * 50))
        for step in range(1, steps + 1):
            goal = round(origin + (target - origin) * step / steps)
            self.bus.write(self.port, servo, "goal", goal)
            time.sleep(0.02)
            position = find(self.port, servo, bus=self.bus)
            if abs(position - goal) > 250:
                raise RuntimeError(f"servo {servo} is held back at count {position} on the way to {goal}, stopping")

    def go_to(self, pose, reach):
        """Bring the arm to `pose` (servo, count pairs, in order), leaving `reach` counts of room inside the limits."""
        targets = []
        for servo, count in pose:
            target = self.clamp(servo, count, reach)
            if servo not in self.powered:
                self.bus.write(self.port, servo, "goal", self.home[servo])  # hold still before power comes on
                self.bus.power_on(self.port, servo)
                self.bus.write(self.port, servo, "torque", 1)
                self.powered.append(servo)
            self.travel(servo, target)
            targets.append(target)
            if (heat := self.bus.read(self.port, servo, "temperature")) is not None and heat >= TOO_HOT:
                raise RuntimeError(f"servo {servo} is at {heat} °C: let the arm cool down, a hot motor also moves differently")
        return dict(zip([s for s, _ in pose], targets))

    def __enter__(self):
        return self

    def __exit__(self, *_):
        previous = {n: interrupts.signal(n, interrupts.SIG_IGN) for n in (interrupts.SIGINT, interrupts.SIGTERM)}
        try:  # a second Ctrl-C must not leave the arm powered in mid air
            for servo in reversed(self.powered):
                try:
                    self.travel(servo, self.home[servo])
                except RuntimeError as problem:
                    print(problem)
            time.sleep(0.3)
            for servo in self.powered:
                self.bus.write(self.port, servo, "torque", 0)
            on = [s for s in self.powered if self.bus.read(self.port, s, "torque") != 0]
            if on:
                print(f"could not confirm that servos {on} are switched off: the arm may still be holding itself up, so support it and cut its power")
        finally:
            for n, handler in previous.items():
                interrupts.signal(n, handler)


def record_move(arm, centre, kind, amplitude, duration, rate=200.0, telemetry=False):
    """One log around `centre` (servo: count). Returns rows of (t, commands, angles, t_read, telemetry): `t` is
    taken just before the goals are written, `t_read` just after the positions come back. `telemetry` is each
    servo's speed, load, voltage, current and temperature from the same read, or None on a bus without it."""
    servos = arm.servos
    if kind in ("steps", "small"):
        signals = [steps_signal(duration, amplitude, 0.37 * i) for i in range(len(servos))]
    else:
        seed = int(kind.removeprefix("random"))
        signals = [random_signal(duration, amplitude, seed * 100 + i) for i in range(len(servos))]
    reach = round(amplitude / TO_RAD)
    rows, missed, silent, began = [], 0, 0, time.perf_counter()
    while (now := time.perf_counter() - began) <= duration:
        offsets = [max(-reach, min(reach, round(f(now) / TO_RAD))) for f in signals]
        goals = [arm.clamp(s, centre[s] + o) for s, o in zip(servos, offsets)]
        arm.bus.write_goals(arm.port, servos, goals)
        states = arm.bus.read_states(arm.port, servos) if telemetry and hasattr(arm.bus, "read_states") else None
        positions = arm.bus.read_positions(arm.port, servos) if states is None else [None if s is None else s[0] for s in states]
        read = time.perf_counter() - began
        if None in positions:
            missed, silent = missed + 1, silent + 1
            if silent == 10:  # about 0.3 s: stop commanding an arm that cannot be seen
                raise RuntimeError("the arm has stopped answering: unplug the USB cable and plug it in again, and check its power")
        else:
            silent = 0
            rows.append((now, goals, positions, read, states and [s[1:] for s in states]))
        time.sleep(max(0.0, 1 / rate - (time.perf_counter() - began - now)))
    return rows, missed


TELEMETRY = ("speed", "load", "voltage", "current", "temperature")


def write_log(path, rows, names=NAMES, zero=ZERO):
    """Columns t, command_<joint>, angle_<joint>, t_read, then speed, load, voltage, current and temperature
    of every joint when the bus reported them."""
    extra = bool(rows) and rows[0][4] is not None
    with open(path, "w") as file:
        file.write("t," + ",".join(f"command_{n}" for n in names) + "," + ",".join(f"angle_{n}" for n in names) + ",t_read")
        file.write("".join(f",{k}_{n}" for k in TELEMETRY for n in names) if extra else "")
        file.write("\n")
        for t, goals, positions, read, telemetry in rows:
            values = [(c - z) * TO_RAD for c, z in zip(goals, zero)] + [(p - z) * TO_RAD for p, z in zip(positions, zero)]
            file.write(f"{t:.5f}," + ",".join(f"{v:.6f}" for v in values) + f",{read:.5f}")
            file.write("".join(f",{s[k]:.6g}" for k in range(len(TELEMETRY)) for s in telemetry) if extra else "")
            file.write("\n")


def write_temperatures(path, log, before, after, names=NAMES):
    """Append each servo's temperature (°C) at the start and end of `log`; empty where a read failed."""
    new = not path.exists()
    with open(path, "a") as file:
        if new:
            file.write("log," + ",".join(f"{w}_{n}" for w in ("start", "end") for n in names) + "\n")
        file.write(log + "," + ",".join("" if v is None else str(v) for v in before + after) + "\n")


def write_settings(path, rows):
    """One row per servo of what `bus.settings` read (Dynamixel: modes and firmware profile)."""
    with open(path, "w") as file:
        file.write(",".join(rows[0]) + "\n")
        file.writelines(",".join("" if v is None else str(v) for v in row.values()) + "\n" for row in rows)


BACKENDS = {"feetech": (Feetech, ZERO, POSES), "dynamixel": (Dynamixel, Dynamixel.zero, Dynamixel.poses)}


def record(port_name, folder, plan=PLAN, zero=None, names=NAMES, serial_port=None, servos="feetech", telemetry=False, calibration=None):
    """Record every move of `plan` into `folder`; returns the CSV paths in plan order, the test last.
    `servos` is "feetech" (SO-100, SO-101) or "dynamixel" (Koch v1.1; not run on hardware).
    `calibration` is a LeRobot calibration from `actuatorid.lerobot.read_calibration` for `names`."""
    backend, default_zero, poses = BACKENDS[servos]
    ids = list(range(1, len(names) + 1))
    expected = None
    if calibration is not None:
        ids = [calibration[n]["id"] for n in names]
        expected = {calibration[n]["id"]: (calibration[n]["range_min"], calibration[n]["range_max"]) for n in names}
        poses = {pose: [(ids[servo - 1], count) for servo, count in targets] for pose, targets in poses.items()}  # servo k is joint k
    bus, zero = backend(), default_zero if zero is None else zero
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    if serial_port is None:
        try:
            import serial  # pyserial
        except ImportError:
            from . import ui

            raise ui.UserError("talking to the arm needs pyserial, which is not installed", 'pip install "actuatorid[arm]"') from None

        serial_port = serial.Serial(port_name, bus.baud, timeout=0.02)
        time.sleep(0.2)
    paths = []

    def stop(*_):
        raise KeyboardInterrupt

    interrupts.signal(interrupts.SIGTERM, stop)
    try:
        with Arm(serial_port, ids, bus, expected) as arm:
            if arm.settings:
                write_settings(folder / "servos.csv", arm.settings)
            for pose_name, kind, amplitude, duration in plan:
                centre = arm.go_to(poses[pose_name], round(amplitude / TO_RAD))
                time.sleep(1.0)  # come to rest before the log starts
                before = [arm.bus.read(arm.port, s, "temperature") for s in arm.servos]
                rows, missed = record_move(arm, centre, kind, amplitude, duration, telemetry=telemetry)
                after = [arm.bus.read(arm.port, s, "temperature") for s in arm.servos]
                path = folder / f"{pose_name}_{kind}.csv"
                write_log(path, rows, names, zero)
                write_temperatures(folder / "temperatures.csv", path.name, before, after, names)
                print(f"{path}: {len(rows)} samples, {missed} missed reads")
                if missed > 0.05 * max(1, len(rows)):
                    raise RuntimeError(f"{missed} missed reads in {path}: check the cable, and that no other program uses the port")
                paths.append(path)
    finally:
        serial_port.close()
    return paths
