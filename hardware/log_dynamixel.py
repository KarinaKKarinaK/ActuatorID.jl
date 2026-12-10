"""Record a test move of one Dynamixel X-series servo (Koch arm, WidowX, OpenManipulator).

Writes the CSV that ActuatorID.jl reads: time in seconds, commanded and measured
angle in radians, both relative to where the joint was when the script started.

    python hardware/log_dynamixel.py --id 1 --out base.csv           # read only, no motion
    python hardware/log_dynamixel.py --id 1 --out base.csv --move    # runs the test move

STATUS: written from the Dynamixel Protocol 2.0 control table of the X series
(XL330, XL430, XC430, XM430). It has not been run on hardware. Try it first on a
single servo with nothing attached, and check the control table of your model:
other series use different addresses.

Safety: the joint moves at most `--amplitude` radians (default 0.15, about 9 degrees)
either side of its starting angle, so start it mid-travel with room to move.
The motor is switched off again when the script ends, including on Ctrl-C.
Needs `dynamixel_sdk` (pip install dynamixel-sdk).
"""

import argparse
import math
import sys
import time

from dynamixel_sdk import COMM_SUCCESS, PacketHandler, PortHandler

COUNTS_PER_TURN = 4096
TORQUE_ENABLE, GOAL_POSITION, PRESENT_POSITION = 64, 116, 132  # X-series control table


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
    parser.add_argument("--port", required=True, help="serial port, for example /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=1_000_000)
    parser.add_argument("--move", action="store_true", help="actually command the test move")
    parser.add_argument("--amplitude", type=float, default=0.15, help="largest move from the start, rad")
    parser.add_argument("--duration", type=float, default=8.0, help="length of the log, s")
    parser.add_argument("--rate", type=float, default=200.0, help="target samples per second")
    args = parser.parse_args()
    if not 0 < args.amplitude <= 0.6:
        sys.exit("amplitude must be between 0 and 0.6 rad")

    port = PortHandler(args.port)
    packets = PacketHandler(2.0)
    if not (port.openPort() and port.setBaudRate(args.baud)):
        sys.exit(f"cannot open {args.port}")

    def position() -> int | None:
        value, result, error = packets.read4ByteTxRx(port, args.id, PRESENT_POSITION)
        if result != COMM_SUCCESS or error != 0:
            return None
        return value - (1 << 32) if value >= (1 << 31) else value  # signed, for multi-turn modes

    start = position()
    if start is None:
        sys.exit(f"servo {args.id} does not answer on {args.port}")
    reach = round(args.amplitude * COUNTS_PER_TURN / (2 * math.pi))
    print(f"servo {args.id} at count {start}; {'moving' if args.move else 'read only, add --move to run the test move'}")

    to_rad = 2 * math.pi / COUNTS_PER_TURN
    rows, missed = [], 0
    try:
        if args.move:
            packets.write4ByteTxRx(port, args.id, GOAL_POSITION, start & 0xFFFFFFFF)  # hold before power comes on
            packets.write1ByteTxRx(port, args.id, TORQUE_ENABLE, 1)
        began = time.perf_counter()
        while (now := time.perf_counter() - began) <= args.duration:
            command = test_signal(now, args.duration, args.amplitude) if args.move else 0.0
            if args.move:
                goal = start + max(-reach, min(reach, round(command / to_rad)))
                packets.write4ByteTxRx(port, args.id, GOAL_POSITION, goal & 0xFFFFFFFF)
            measured = position()
            if measured is None:
                missed += 1
            else:
                rows.append((now, command, (measured - start) * to_rad))
            time.sleep(max(0.0, 1 / args.rate - (time.perf_counter() - began - now)))
    finally:
        if args.move:
            packets.write1ByteTxRx(port, args.id, TORQUE_ENABLE, 0)
        port.closePort()

    with open(args.out, "w") as file:
        file.write("t,command,angle\n")
        file.writelines(f"{t:.5f},{u:.6f},{a:.6f}\n" for t, u, a in rows)
    print(f"wrote {len(rows)} samples to {args.out} ({len(rows) / args.duration:.0f} per second, {missed} missed reads)")


if __name__ == "__main__":
    main()
