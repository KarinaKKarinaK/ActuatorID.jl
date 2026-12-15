"""Record a follower arm copying a leader arm moved by hand (Feetech STS, SO-100 and SO-101).

Writes the CSV that `load_log_matrix` reads: what the follower was told and where it
was, in radians relative to its pose. This is natural human motion, the kind of data a
LeRobot recording holds, to test a fitted model on moves no test signal looks like.

    python hardware/teleoperate.py --leader /dev/cu.usbmodemA --follower /dev/cu.usbmodemB \
        --pose 3:2500,2:1400,1:2047,4:2047,5:2047,6:2047 \
        --names shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper --out teleop.csv

The follower goes slowly to `--pose` first. From then on it copies how far each leader
joint is from where it was at that moment, so the two arms need not be in the same
pose and no calibration has to agree. Every joint stays within `--reach` radians of
the pose and inside the limits stored in its servo, and is never asked to move faster
than `--speed`. The leader's motors are switched off at the start: hold it. The
follower returns to where it started and is switched off at the end, also on Ctrl-C.

STATUS: run on a real SO-101 leader and follower. Needs `pyserial`.
"""

import argparse
import math
import signal as interrupts
import sys
import time

import serial

from log_feetech import COUNTS_PER_TURN, GOAL_POSITION, READ, TORQUE_ENABLE, packet, read_position, reply, write
from log_feetech_arm import read_positions, read_states, write_goals

TO_RAD = 2 * math.pi / COUNTS_PER_TURN


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("--leader", required=True, help="serial port of the arm moved by hand")
    parser.add_argument("--follower", required=True, help="serial port of the arm that copies it")
    parser.add_argument("--pose", required=True, help="follower servo:count pairs, in the order to move them")
    parser.add_argument("--names", required=True, help="joint names for the columns, in servo number order")
    parser.add_argument("--out", required=True, help="CSV file to write")
    parser.add_argument("--reach", default="0.4", help="largest move from the pose, rad: one value or one per joint")
    parser.add_argument("--signs", default="1", help="1 or -1 per joint, for a leader joint that turns the other way")
    parser.add_argument("--speed", type=float, default=3.0, help="fastest the follower is asked to move, rad/s")
    parser.add_argument("--duration", type=float, default=60.0, help="length of the log, s")
    parser.add_argument("--rate", type=float, default=150.0, help="target samples per second")
    parser.add_argument("--full", action="store_true", help="also record speed, load, voltage, current and temperature of every follower servo")
    args = parser.parse_args()

    order = [tuple(int(v) for v in item.split(":")) for item in args.pose.split(",")]
    servos = sorted(servo for servo, _ in order)
    pose = [dict(order)[servo] for servo in servos]
    names = args.names.split(",")
    spread = lambda text: [float(v) for v in text.split(",")] * (1 if "," in text else len(servos))
    reach, signs = [round(r / TO_RAD) for r in spread(args.reach)], spread(args.signs)
    if not (len(names) == len(reach) == len(signs) == len(servos)) or max(reach) * TO_RAD > 0.6:
        sys.exit("need one name per servo, and a reach of at most 0.6 rad")

    leader = serial.Serial(args.leader, 1_000_000, timeout=0.02)
    follower = serial.Serial(args.follower, 1_000_000, timeout=0.02)
    time.sleep(0.2)

    def register(port, servo, address):
        port.reset_input_buffer()
        port.write(packet(servo, READ, bytes([address, 2])))
        data = reply(port, servo, 2)
        if data is None:
            sys.exit(f"no answer from servo {servo}")
        return int.from_bytes(data, "little")

    low = [max(register(follower, s, 9), c - r) for s, c, r in zip(servos, pose, reach)]  # 9, 11: the servo's own limits
    high = [min(register(follower, s, 11), c + r) for s, c, r in zip(servos, pose, reach)]
    start = read_positions(follower, servos)
    if None in start or None in read_positions(leader, servos):
        sys.exit("a servo did not answer")

    def travel(servo: int, origin: int, target: int) -> None:
        """Move slowly, 0.3 rad/s, and give up if the servo is held back on the way."""
        steps = max(1, round(abs(target - origin) * TO_RAD / 0.3 * 50))
        for step in range(1, steps + 1):
            goal = round(origin + (target - origin) * step / steps)
            write(follower, servo, GOAL_POSITION, goal, 2)
            time.sleep(0.02)
            position = read_position(follower, servo)
            if position is not None and abs(position - goal) > 250:
                raise RuntimeError(f"servo {servo} is held back at count {position}, stopping")

    def stop(*_):
        raise KeyboardInterrupt

    interrupts.signal(interrupts.SIGTERM, stop)
    interrupts.signal(interrupts.SIGHUP, stop)
    rows, missed, powered = [], 0, []
    try:
        for servo in servos:
            write(leader, servo, TORQUE_ENABLE, 0, 1)  # the leader is moved by hand
        for servo, target in order:
            origin = start[servos.index(servo)]
            write(follower, servo, GOAL_POSITION, origin, 2)  # hold the current angle before power comes on
            write(follower, servo, TORQUE_ENABLE, 1, 1)
            powered.append((servo, origin, target))
            travel(servo, origin, target)
        time.sleep(1.0)
        zero = read_positions(leader, servos)
        if None in zero:
            raise RuntimeError("the leader did not answer")
        print(f"following the leader for {args.duration:.0f} s", flush=True)
        goals, last = list(pose), list(zero)
        most = args.speed / TO_RAD / args.rate  # counts per sample
        began = time.perf_counter()
        while (now := time.perf_counter() - began) <= args.duration:
            hand = read_positions(leader, servos)
            last = [l if h is None else h for h, l in zip(hand, last)]
            for i in range(len(servos)):
                wanted = max(low[i], min(high[i], pose[i] + round(signs[i] * (last[i] - zero[i]))))
                goals[i] = round(goals[i] + max(-most, min(most, wanted - goals[i])))
            write_goals(follower, servos, goals)
            states = read_states(follower, servos) if args.full else None
            positions = [state and state[0] for state in states] if args.full else read_positions(follower, servos)
            if None in positions:
                missed += 1
            else:
                extra = [state[k] * (TO_RAD if k == 1 else 1) for k in range(1, 6) for state in states] if args.full else []
                rows.append((now, [(g - c) * TO_RAD for g, c in zip(goals, pose)], [(p - c) * TO_RAD for p, c in zip(positions, pose)] + extra))
            time.sleep(max(0.0, 1 / args.rate - (time.perf_counter() - began - now)))
    finally:
        for number in (interrupts.SIGINT, interrupts.SIGTERM, interrupts.SIGHUP):
            interrupts.signal(number, interrupts.SIG_IGN)
        for servo, origin, target in reversed(powered):
            try:
                position = read_position(follower, servo)
                travel(servo, target if position is None else position, origin)
            except RuntimeError as problem:
                print(problem)
        time.sleep(0.3)
        for servo, _, _ in powered:
            write(follower, servo, TORQUE_ENABLE, 0, 1)
        leader.close()
        follower.close()

    with open(args.out, "w") as file:
        kinds = ["command", "angle"] + (["speed", "load", "voltage", "current", "temperature"] if args.full else [])
        file.write("t," + ",".join(f"{kind}_{n}" for kind in kinds for n in names) + "\n")
        file.writelines(f"{t:.5f}," + ",".join(f"{v:.6g}" for v in commands + angles) + "\n" for t, commands, angles in rows)
    print(f"wrote {len(rows)} samples to {args.out} ({len(rows) / args.duration:.0f} per second, {missed} missed reads)")


if __name__ == "__main__":
    main()
