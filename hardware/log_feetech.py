"""Record a test move of one Feetech STS servo (the motors of the SO-100 and SO-101).

Writes the CSV that ActuatorID.jl reads: time in seconds, commanded and measured
angle in radians, both relative to where the joint was when the script started.

    python hardware/log_feetech.py --id 5 --out wrist_roll.csv          # read only, no motion
    python hardware/log_feetech.py --id 5 --out wrist_roll.csv --move   # runs the test move

STATUS: run on a real SO-101 (STS3215 servos), on all six joints. Try it first
without `--move`, which only reads.

Safety: the joint moves at most `--amplitude` radians (default 0.15, about 9 degrees)
either side of its starting angle, so start it mid-travel with room to move, or give
`--centre` to move it slowly to another angle first. `--hold` keeps other servos of
the arm powered so that they stay in place, and can bring them to a pose first:

    python hardware/log_feetech.py --id 2 --centre 1300 --hold 3:2600,1,4,5,6 --out lift.csv --move

Everything returns slowly to where it started and is switched off when the script
ends, including on Ctrl-C. `--low` and `--high` bound the counts the servo may be sent to.
Needs `pyserial`.
"""

import argparse
import glob
import math
import sys
import time

import serial

COUNTS_PER_TURN = 4096
TORQUE_ENABLE, ACCELERATION, GOAL_POSITION, PRESENT_POSITION = 40, 41, 42, 56  # register addresses
READ, WRITE = 2, 3  # instructions


def packet(servo: int, instruction: int, params: bytes = b"") -> bytes:
    body = bytes([servo, len(params) + 2, instruction]) + params
    return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])


def reply(port: serial.Serial, servo: int, count: int) -> bytes | None:
    """Payload of a status packet with `count` data bytes, or None if it is missing or damaged."""
    frame = port.read(6 + count)
    if len(frame) < 6 + count or frame[:2] != b"\xff\xff" or frame[2] != servo:
        return None
    if (~sum(frame[2:-1])) & 0xFF != frame[-1]:
        return None
    return frame[5 : 5 + count]


def read_position(port: serial.Serial, servo: int) -> int | None:
    port.reset_input_buffer()
    port.write(packet(servo, READ, bytes([PRESENT_POSITION, 2])))
    data = reply(port, servo, 2)
    return None if data is None else int.from_bytes(data, "little")


def read_register(port: serial.Serial, servo: int, address: int, size: int = 1) -> int | None:
    port.reset_input_buffer()
    port.write(packet(servo, READ, bytes([address, size])))
    data = reply(port, servo, size)
    return None if data is None else int.from_bytes(data, "little")


def read_state(port: serial.Serial, servo: int):
    """Position (counts), speed (counts/s), load (fraction of full), volts, deg C and amps in one read."""
    port.reset_input_buffer()
    port.write(packet(servo, READ, bytes([PRESENT_POSITION, 15])))
    data = reply(port, servo, 15)
    if data is None:
        return None
    signed = lambda low, bit: (-1 if data[low + 1] & (1 << (bit - 8)) else 1) * (int.from_bytes(data[low : low + 2], "little") & ((1 << bit) - 1))
    return (int.from_bytes(data[0:2], "little"), signed(2, 15), signed(4, 10) / 1000, data[6] / 10, data[7], signed(13, 15) * 0.0065)


def write(port: serial.Serial, servo: int, address: int, value: int, size: int) -> None:
    port.reset_input_buffer()
    port.write(packet(servo, WRITE, bytes([address]) + value.to_bytes(size, "little")))
    reply(port, servo, 0)


def test_signal(time_s: float, duration: float, amplitude: float) -> float:
    """Same command as `test_signal` in the Julia package: four steps, then a sine sweep."""
    half = duration / 2
    if time_s < half:
        return amplitude * (0.0, 1.0, -0.5, 0.5)[min(3, int(4 * time_s / half))]
    s = time_s - half
    low, high = 0.2, 3.0
    return amplitude / 2 * math.sin(2 * math.pi * (low * s + (high - low) * s**2 / (2 * half)))


def slow_signal(time_s: float, amplitude: float) -> float:
    """Back and forth at a constant 0.15 rad/s, where friction decides the tracking error."""
    phase = (0.15 * time_s) % (4 * amplitude)
    return phase if phase < amplitude else 2 * amplitude - phase if phase < 3 * amplitude else phase - 4 * amplitude


def random_signal(duration: float, amplitude: float, seed: int):
    """Steps to random angles, each kept for 0.3 to 1.2 s. A move to check a fit against."""
    import random

    draw = random.Random(seed)
    times, targets, now = [0.0], [0.0], 0.5
    while now < duration:
        times.append(now)
        targets.append(draw.uniform(-amplitude, amplitude))
        now += draw.uniform(0.3, 1.2)
    return lambda time_s: targets[max(i for i, start in enumerate(times) if start <= time_s)]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--id", type=int, required=True, help="servo number on the bus")
    parser.add_argument("--out", required=True, help="CSV file to write")
    parser.add_argument("--port", default=None, help="serial port, found automatically on macOS and Linux")
    parser.add_argument("--move", action="store_true", help="actually command the test move")
    parser.add_argument("--amplitude", type=float, default=0.15, help="largest move from the start, rad")
    parser.add_argument("--duration", type=float, default=8.0, help="length of the log, s")
    parser.add_argument("--rate", type=float, default=200.0, help="target samples per second")
    parser.add_argument("--signal", default="steps", help="steps (default), slow, or random:SEED")
    parser.add_argument("--full", action="store_true", help="also record speed, load, voltage, temperature and current")
    parser.add_argument("--centre", type=int, default=None, help="count to move to first and test around (default: stay)")
    parser.add_argument("--hold", default="", help="other servos to keep powered, as 2,3 or with a count to move to first, 3:2600")
    parser.add_argument("--low", type=int, default=0, help="lowest count the servo may be sent to")
    parser.add_argument("--high", type=int, default=COUNTS_PER_TURN - 1, help="highest count the servo may be sent to")
    parser.add_argument("--stay", action="store_true", help="end in the pose with the motors on, for an arm that does not hold a pose with the motors off")
    args = parser.parse_args()
    if not 0 < args.amplitude <= 0.6:
        sys.exit("amplitude must be between 0 and 0.6 rad")

    found = glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")
    if args.port is None and len(found) > 1:  # e.g. leader and follower both plugged in: never guess
        sys.exit(f"several serial ports found ({', '.join(sorted(found))}), pass --port")
    name = args.port or (found[0] if found else None)
    if name is None:
        sys.exit("no serial port found, pass --port")
    port = serial.Serial(name, 1_000_000, timeout=0.02)
    time.sleep(0.2)

    start = read_position(port, args.id)
    if start is None:
        sys.exit(f"servo {args.id} does not answer on {name}")
    reach = round(args.amplitude * COUNTS_PER_TURN / (2 * math.pi))
    centre = start if args.centre is None else args.centre
    if not max(reach, args.low + reach) <= centre <= min(COUNTS_PER_TURN - 1, args.high) - reach:
        sys.exit(f"count {centre} is too close to the end of the travel for this amplitude")
    # other servos: where they are now and where to bring them before the test
    others = []
    for item in filter(None, args.hold.split(",")):
        servo, _, target = item.partition(":")
        now = read_position(port, int(servo))
        if now is None:
            sys.exit(f"servo {servo} does not answer on {name}")
        others.append((int(servo), now, int(target) if target else now))
    print(f"servo {args.id} on {name} at count {start}; {'moving' if args.move else 'read only, add --move to run the test move'}")

    if args.signal == "steps":
        signal = lambda now: test_signal(now, args.duration, args.amplitude)
    elif args.signal == "slow":
        signal = lambda now: slow_signal(now, args.amplitude)
    elif args.signal.startswith("random:"):
        signal = random_signal(args.duration, args.amplitude, int(args.signal[7:]))
    else:
        sys.exit("signal must be steps, slow or random:SEED")

    to_rad = 2 * math.pi / COUNTS_PER_TURN
    rows, missed = [], 0
    powered = []

    def travel(servo: int, origin: int, target: int) -> None:
        """Move slowly, 0.3 rad/s, and give up if the servo is held back on the way."""
        steps = max(1, round(abs(target - origin) * to_rad / 0.3 * 50))
        for step in range(1, steps + 1):
            goal = round(origin + (target - origin) * step / steps)
            write(port, servo, GOAL_POSITION, goal, 2)
            time.sleep(0.02)
            position = read_position(port, servo)
            if position is not None and abs(position - goal) > 250:
                raise RuntimeError(f"servo {servo} is held back at count {position}, stopping")

    def stop(*_):
        raise KeyboardInterrupt

    import signal as signals

    signals.signal(signals.SIGTERM, stop)
    signals.signal(signals.SIGHUP, stop)
    finished = False
    try:
        if args.move:
            for servo, now, target in others + [(args.id, start, centre)]:
                write(port, servo, GOAL_POSITION, now, 2)  # hold the current angle before power comes on
                write(port, servo, TORQUE_ENABLE, 1, 1)
                powered.append((servo, now, target))
                travel(servo, now, target)
            if powered[-1][1] != centre or others:
                time.sleep(1.0)  # come to rest before the log starts
        start = centre if args.move else start
        began = time.perf_counter()
        while (now := time.perf_counter() - began) <= args.duration:
            command = signal(now) if args.move else 0.0
            if args.move:
                goal = start + max(-reach, min(reach, round(command / to_rad)))
                write(port, args.id, GOAL_POSITION, goal, 2)
            state = read_state(port, args.id) if args.full else None
            position = state[0] if state else read_position(port, args.id)
            if position is None:
                missed += 1
            else:
                extra = (state[1] * to_rad, *state[2:]) if state else ()
                rows.append((now, command, (position - start) * to_rad, *extra))
            time.sleep(max(0.0, 1 / args.rate - (time.perf_counter() - began - now)))
        finished = True
    finally:
        stay = args.stay and finished  # after a failure or an interrupt everything still goes back and is switched off
        # back to where every servo was, in reverse order, then power off; a second
        # interrupt must not cut this short and leave the arm powered in mid air
        for number in (signals.SIGINT, signals.SIGTERM, signals.SIGHUP):
            signals.signal(number, signals.SIG_IGN)
        for servo, origin, target in reversed(powered):
            try:
                position = read_position(port, servo)
                travel(servo, target if position is None else position, target if stay else origin)
            except RuntimeError as problem:
                print(problem)
        time.sleep(0.3)
        for servo, _, _ in [] if stay else powered:
            write(port, servo, TORQUE_ENABLE, 0, 1)
        port.close()

    with open(args.out, "w") as file:
        file.write("t,command,angle" + (",speed,load,voltage,temperature,current" if args.full else "") + "\n")
        file.writelines(f"{row[0]:.5f}," + ",".join(f"{v:.6g}" if i > 1 else f"{v:.6f}" for i, v in enumerate(row[1:])) + "\n" for row in rows)
    rate = len(rows) / args.duration
    print(f"wrote {len(rows)} samples to {args.out} ({rate:.0f} per second, {missed} missed reads)")


if __name__ == "__main__":
    main()
