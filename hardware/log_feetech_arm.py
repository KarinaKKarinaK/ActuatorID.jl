"""Record a test move of all joints of a Feetech STS arm at once (SO-100, SO-101).

Writes the CSV that `load_log_matrix` reads: time in seconds, then the commanded and
the measured angle of every joint in radians, relative to the pose the move is made around.

    python hardware/log_feetech_arm.py --pose 3:2500,2:1400,1:2047,4:2047,5:2047,6:2047 \
        --names shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper --out arm.csv          # read only
    python hardware/log_feetech_arm.py --pose ... --names ... --out arm.csv --move

`--pose` lists servo:count in the order in which the servos are brought to the pose;
they go back in the reverse order. Every joint then moves at most `--amplitude`
radians either side of its pose, each with its own timing. Everything returns slowly
to where it started and is switched off when the script ends, including on Ctrl-C.

STATUS: run on a real SO-101, including the telemetry columns and an interrupt mid-move. Needs `pyserial`.
"""

import argparse
import glob
import math
import sys
import time

import serial

from log_feetech import ACCELERATION, COUNTS_PER_TURN, GOAL_POSITION, read_register, PRESENT_POSITION, TORQUE_ENABLE, packet, random_signal, read_position, test_signal, write

EVERYONE, SYNC_READ, SYNC_WRITE = 0xFE, 0x82, 0x83


def read_positions(port, servos):
    """All positions from one request. None for a servo whose answer is missing or damaged."""
    port.reset_input_buffer()
    port.write(packet(EVERYONE, SYNC_READ, bytes([PRESENT_POSITION, 2, *servos])))
    frames = port.read(8 * len(servos))
    result = []
    for index, servo in enumerate(servos):
        frame = frames[8 * index : 8 * index + 8]
        good = len(frame) == 8 and frame[:3] == bytes([0xFF, 0xFF, servo]) and (~sum(frame[2:7])) & 0xFF == frame[7]
        result.append(int.from_bytes(frame[5:7], "little") if good else None)
    return result


def read_states(port, servos):
    """Position, speed (counts/s), load (fraction of full drive), volts, amps and temperature (C) of every servo from one request."""
    port.reset_input_buffer()
    port.write(packet(EVERYONE, SYNC_READ, bytes([PRESENT_POSITION, 15, *servos])))
    frames = port.read(21 * len(servos))
    result = []
    for index, servo in enumerate(servos):
        frame = frames[21 * index : 21 * index + 21]
        if not (len(frame) == 21 and frame[:3] == bytes([0xFF, 0xFF, servo]) and (~sum(frame[2:20])) & 0xFF == frame[20]):
            result.append(None)
            continue
        data = frame[5:20]
        signed = lambda low, bit: (-1 if data[low + 1] & (1 << (bit - 8)) else 1) * (int.from_bytes(data[low : low + 2], "little") & ((1 << bit) - 1))
        result.append((int.from_bytes(data[0:2], "little"), signed(2, 15), signed(4, 10) / 1000, data[6] / 10, signed(13, 15) * 0.0065, data[7]))
    return result


def write_goals(port, servos, goals):
    data = b"".join(bytes([servo]) + goal.to_bytes(2, "little") for servo, goal in zip(servos, goals))
    port.write(packet(EVERYONE, SYNC_WRITE, bytes([GOAL_POSITION, 2]) + data))


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--pose", required=True, help="servo:count pairs, in the order to move them")
    parser.add_argument("--names", required=True, help="joint names for the columns, in servo number order")
    parser.add_argument("--out", required=True, help="CSV file to write")
    parser.add_argument("--port", default=None, help="serial port, found automatically on macOS and Linux")
    parser.add_argument("--move", action="store_true", help="actually command the test move")
    parser.add_argument("--amplitude", type=float, default=0.2, help="largest move from the pose, rad")
    parser.add_argument("--duration", type=float, default=10.0, help="length of the log, s")
    parser.add_argument("--rate", type=float, default=200.0, help="target samples per second")
    parser.add_argument("--signal", default="steps", help="steps (default), random:SEED, file:PATH or policy:PATH:SEED")
    parser.add_argument("--acceleration", type=int, default=None, help="set the servos' Acceleration register first (LeRobot writes 254; on the SO-101 it changes little)")
    parser.add_argument("--full", action="store_true", help="also record speed, load, voltage, current and temperature of every servo")
    parser.add_argument("--stay", action="store_true", help="end in the pose with the motors on, for an arm that does not hold a pose with the motors off")
    args = parser.parse_args()
    if not 0 < args.amplitude <= 0.4:
        sys.exit("amplitude must be between 0 and 0.4 rad")

    order = [tuple(int(v) for v in item.split(":")) for item in args.pose.split(",")]
    servos = sorted(servo for servo, _ in order)
    pose = dict(order)
    names = args.names.split(",")
    if len(names) != len(servos):
        sys.exit("need one name per servo")

    found = glob.glob("/dev/cu.usbmodem*") + glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*")
    if args.port is None and len(found) > 1:  # e.g. leader and follower both plugged in: never guess
        sys.exit(f"several serial ports found ({', '.join(sorted(found))}), pass --port")
    name = args.port or (found[0] if found else None)
    if name is None:
        sys.exit("no serial port found, pass --port")
    port = serial.Serial(name, 1_000_000, timeout=0.02)
    time.sleep(0.2)

    to_rad = 2 * math.pi / COUNTS_PER_TURN
    reach = round(args.amplitude / to_rad)
    if args.signal == "steps":
        signals = [lambda now, shift=0.37 * i: test_signal((now + shift) % args.duration, args.duration, args.amplitude) for i in range(len(servos))]
    elif args.signal.startswith("random:"):
        signals = [random_signal(args.duration, args.amplitude, int(args.signal[7:]) * 100 + i) for i in range(len(servos))]
    elif args.signal.startswith("file:"):
        # commands from a CSV with t and command_<name>, relative to the pose, as hardware/sim_to_real_policy.py writes them
        import numpy as np
        table = np.genfromtxt(args.signal[5:], delimiter=",", names=True)
        signals = [lambda now, c=table[f"command_{n}"]: float(np.interp(now, table["t"], c)) for n in names]
    elif args.signal.startswith("policy:"):
        # a feedback policy from hardware/learned_policy.py: commands from the angles just read
        from learned_policy import load_policy
        path, seed = args.signal[7:].rsplit(":", 1)
        policy = load_policy(path, int(seed), args.duration)
    else:
        sys.exit("signal must be steps, random:SEED, file:PATH or policy:PATH:SEED")
    closed_loop = args.signal.startswith("policy:")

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

    start = read_positions(port, servos)
    if None in start:
        sys.exit(f"no answer from servo {servos[start.index(None)]} on {name}")
    print(f"servos {servos} on {name} at counts {start}; {'moving' if args.move else 'read only, add --move to run the test move'}")
    centre = [pose[servo] if args.move else now for servo, now in zip(servos, start)]

    rows, missed, powered = [], 0, []
    def stop(*_):
        raise KeyboardInterrupt

    import signal as interrupts

    interrupts.signal(interrupts.SIGTERM, stop)
    interrupts.signal(interrupts.SIGHUP, stop)
    finished = False
    # the firmware ramps toward every command at this acceleration (100 counts/s^2 per unit,
    # 254 is what LeRobot writes; at 0 and 254 the SO-101 moves within 2.8 mrad); pinned for repeatability
    if args.acceleration is not None:
        for servo in servos:
            write(port, servo, ACCELERATION, args.acceleration, 1)
    print("Acceleration registers:", [read_register(port, servo, ACCELERATION) for servo in servos], file=sys.stderr)
    try:
        if args.move:
            for servo, target in order:
                origin = start[servos.index(servo)]
                write(port, servo, GOAL_POSITION, origin, 2)  # hold the current angle before power comes on
                write(port, servo, TORQUE_ENABLE, 1, 1)
                powered.append((servo, origin, target))
                travel(servo, origin, target)
            time.sleep(1.0)  # come to rest before the log starts
        began = time.perf_counter()
        while (now := time.perf_counter() - began) <= args.duration:
            if closed_loop:
                positions = read_positions(port, servos)
                if None in positions:
                    missed += 1  # keep the last commands until the next good read
                else:
                    angles = [(p - c) * to_rad for p, c in zip(positions, centre)]
                    commands = [float(c) for c in policy(now, angles)] if args.move else [0.0] * len(servos)
                    rows.append((now, commands, angles))
                    if args.move:
                        write_goals(port, servos, [c + max(-reach, min(reach, round(u / to_rad))) for c, u in zip(centre, commands)])
                # on a fixed grid of ticks, as in the simulation the policy learned in; a late tick is not made up
                time.sleep(max(0.0, (int(now * args.rate) + 1) / args.rate - (time.perf_counter() - began)))
                continue
            commands = [signal(now) if args.move else 0.0 for signal in signals]
            if args.move:
                write_goals(port, servos, [c + max(-reach, min(reach, round(u / to_rad))) for c, u in zip(centre, commands)])
            states = read_states(port, servos) if args.full else None
            positions = [state and state[0] for state in states] if args.full else read_positions(port, servos)
            if None in positions:
                missed += 1
            else:
                extra = [state[k] * (to_rad if k == 1 else 1) for k in range(1, 6) for state in states] if args.full else []
                rows.append((now, commands, [(p - c) * to_rad for p, c in zip(positions, centre)] + extra))
            time.sleep(max(0.0, 1 / args.rate - (time.perf_counter() - began - now)))
        finished = True
    finally:
        stay = args.stay and finished  # after a failure or an interrupt everything still goes back and is switched off
        # back to where every servo was, in reverse order, then power off; a second
        # interrupt must not cut this short and leave the arm powered in mid air
        for number in (interrupts.SIGINT, interrupts.SIGTERM, interrupts.SIGHUP):
            interrupts.signal(number, interrupts.SIG_IGN)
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
        kinds = ["command", "angle"] + (["speed", "load", "voltage", "current", "temperature"] if args.full else [])
        file.write("t," + ",".join(f"{kind}_{n}" for kind in kinds for n in names) + "\n")
        file.writelines(f"{t:.5f}," + ",".join(f"{v:.6g}" if i >= 2 * len(names) else f"{v:.6f}" for i, v in enumerate(commands + angles)) + "\n" for t, commands, angles in rows)
    print(f"wrote {len(rows)} samples to {args.out} ({len(rows) / args.duration:.0f} per second, {missed} missed reads)")


if __name__ == "__main__":
    main()
