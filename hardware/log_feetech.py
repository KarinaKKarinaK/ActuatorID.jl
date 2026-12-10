"""Record a test move of one Feetech STS servo (the motors of the SO-100 and SO-101).

Writes the CSV that ActuatorID.jl reads: time in seconds, commanded and measured
angle in radians, both relative to where the joint was when the script started.

    python hardware/log_feetech.py --id 5 --out wrist_roll.csv          # read only, no motion
    python hardware/log_feetech.py --id 5 --out wrist_roll.csv --move   # runs the test move

STATUS: written from the Feetech STS register table and the serial protocol of a
helper that has run on a real SO-101. This script itself has not been run on
hardware yet. Try it first on a single servo with nothing attached.

Safety: the joint moves at most `--amplitude` radians (default 0.15, about 9 degrees)
either side of its starting angle, so start it mid-travel with room to move.
The motor is switched off again when the script ends, including on Ctrl-C.
Needs `pyserial`.
"""

import argparse
import glob
import math
import sys
import time

import serial

COUNTS_PER_TURN = 4096
TORQUE_ENABLE, GOAL_POSITION, PRESENT_POSITION = 40, 42, 56  # register addresses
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


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--id", type=int, required=True, help="servo number on the bus")
    parser.add_argument("--out", required=True, help="CSV file to write")
    parser.add_argument("--port", default=None, help="serial port, found automatically on macOS and Linux")
    parser.add_argument("--move", action="store_true", help="actually command the test move")
    parser.add_argument("--amplitude", type=float, default=0.15, help="largest move from the start, rad")
    parser.add_argument("--duration", type=float, default=8.0, help="length of the log, s")
    parser.add_argument("--rate", type=float, default=200.0, help="target samples per second")
    args = parser.parse_args()
    if not 0 < args.amplitude <= 0.6:
        sys.exit("amplitude must be between 0 and 0.6 rad")

    found = glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")
    name = args.port or (found[0] if found else None)
    if name is None:
        sys.exit("no serial port found, pass --port")
    port = serial.Serial(name, 1_000_000, timeout=0.02)
    time.sleep(0.2)

    start = read_position(port, args.id)
    if start is None:
        sys.exit(f"servo {args.id} does not answer on {name}")
    reach = round(args.amplitude * COUNTS_PER_TURN / (2 * math.pi))
    if not reach < start < COUNTS_PER_TURN - 1 - reach:
        sys.exit(f"servo is at count {start}, too close to the end of its travel for this amplitude")
    print(f"servo {args.id} on {name} at count {start}; {'moving' if args.move else 'read only, add --move to run the test move'}")

    to_rad = 2 * math.pi / COUNTS_PER_TURN
    rows, missed = [], 0
    try:
        if args.move:
            write(port, args.id, GOAL_POSITION, start, 2)  # hold the current angle before power comes on
            write(port, args.id, TORQUE_ENABLE, 1, 1)
        began = time.perf_counter()
        while (now := time.perf_counter() - began) <= args.duration:
            command = test_signal(now, args.duration, args.amplitude) if args.move else 0.0
            if args.move:
                goal = start + max(-reach, min(reach, round(command / to_rad)))
                write(port, args.id, GOAL_POSITION, goal, 2)
            position = read_position(port, args.id)
            if position is None:
                missed += 1
            else:
                rows.append((now, command, (position - start) * to_rad))
            time.sleep(max(0.0, 1 / args.rate - (time.perf_counter() - began - now)))
    finally:
        if args.move:
            write(port, args.id, TORQUE_ENABLE, 0, 1)
        port.close()

    with open(args.out, "w") as file:
        file.write("t,command,angle\n")
        file.writelines(f"{t:.5f},{u:.6f},{a:.6f}\n" for t, u, a in rows)
    rate = len(rows) / args.duration
    print(f"wrote {len(rows)} samples to {args.out} ({rate:.0f} per second, {missed} missed reads)")


if __name__ == "__main__":
    main()
