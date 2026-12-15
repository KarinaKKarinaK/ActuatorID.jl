"""Dynamixel X-series servos for `actuatorid.record`: Protocol 2.0 over pyserial, and the Koch v1.1 follower.

    actuatorid-calibrate --record /dev/ttyUSB0 --servos dynamixel --out my_arm

Only what the recorder needs: read and write one register, sync read Present Position, sync
write Goal Position. Written from the X-series control table (XL330, XL430, XC430, XM430),
the same table on all of them; other series use other addresses. Own code rather than
dynamixel-sdk (Apache-2.0), so that the Feetech and Dynamixel paths share pyserial and the
tests can check every byte on a simulated bus.

Before recording, the arm must be set up and calibrated with LeRobot: the servos in a
position mode, the middle of each joint at count 2047 (Homing Offset) and the joint ranges
in the Min and Max Position Limit registers. In extended position mode, which LeRobot uses
on the Koch, the servo does not enforce those limits itself; the recorder keeps every goal
inside them.

STATUS: not run on hardware. Checked against a simulated bus (python/test_record_dynamixel.py)
and the CRC examples of the ROBOTIS e-manual. Try it first with a hand on the arm's power switch.
"""

HEADER = b"\xff\xff\xfd\x00"
PING, READ, WRITE, SYNC_READ, SYNC_WRITE, STATUS, EVERYONE = 0x01, 0x02, 0x03, 0x82, 0x83, 0x55, 0xFE
# X-series control table: address, size in bytes
MODEL, DRIVE_MODE, OPERATING_MODE, MAX_LIMIT, MIN_LIMIT = (0, 2), (10, 1), (11, 1), (48, 4), (52, 4)
TORQUE_ENABLE, PROFILE_ACCELERATION, PROFILE_VELOCITY = (64, 1), (108, 4), (112, 4)
GOAL_POSITION, PRESENT_POSITION, TEMPERATURE = (116, 4), (132, 4), (146, 1)
POSITION_MODES = {3: "position", 4: "extended position", 5: "current-based position"}

# Koch v1.1 follower as LeRobot runs it (src/lerobot/robots/koch_follower/koch_follower.py, Apache-2.0):
# ids 1 to 6 are shoulder_pan, shoulder_lift (XL430-W250), elbow_flex, wrist_flex, wrist_roll,
# gripper (XL330-M288); extended position mode, the gripper in current-based position mode.
# LeRobot's calibration puts the middle of each joint at count 2047 and stores the range in the
# position limits; shoulder_pan and wrist_roll get the whole turn, 0 to 4095.
# UNVERIFIED on a real Koch: that 2047 is the MuJoCo model's zero, that a positive count is a
# positive model angle, and the poses below. Check the first pose with a hand on the power switch.
KOCH_ZERO = [2047] * 6
KOCH_POSES = {  # servo: count, in the order the servos go to the pose
    "mid": [(3, 2047), (2, 2047), (1, 2047), (4, 2047), (5, 2047), (6, 2047)],  # the pose LeRobot calibrates in
    # every pose moves some joint more than 250 counts from the last, so that a joint held back is noticed
    "high": [(3, 2397), (2, 1697), (1, 2047), (4, 2047), (5, 2047), (6, 2047)],
    "side": [(3, 2047), (2, 2047), (1, 2497), (4, 2347), (5, 2047), (6, 2047)],
}


def crc16(data):
    """CRC-16 of Protocol 2.0 (polynomial 0x8005, start 0, not reflected)."""
    crc = 0
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005 if crc & 0x8000 else crc << 1) & 0xFFFF
    return crc


def stuff(data):
    """An extra 0xFD after every FF FF FD inside a packet, so that it never reads as a header."""
    return data.replace(b"\xff\xff\xfd", b"\xff\xff\xfd\xfd")


def unstuff(data):
    return data.replace(b"\xff\xff\xfd\xfd", b"\xff\xff\xfd")


def packet(servo, instruction, params=b""):
    body = stuff(bytes([instruction]) + params)
    frame = HEADER + bytes([servo]) + (len(body) + 2).to_bytes(2, "little") + body
    return frame + crc16(frame).to_bytes(2, "little")


def _reply(port, servo):
    """Parameters of one status packet from `servo`, or None if it is missing or damaged."""
    head = port.read(7)
    if len(head) < 7 or head[:4] != HEADER or head[4] != servo:
        return None
    length = int.from_bytes(head[5:7], "little")
    rest = port.read(length)
    if length < 4 or len(rest) != length or crc16(head + rest[:-2]) != int.from_bytes(rest[-2:], "little"):
        return None
    body = unstuff(rest[:-2])
    if body[0] != STATUS or body[1] & 0x7F:  # an instruction error: the value is not there
        return None
    if body[1] & 0x80:  # hardware alert: the servo has switched itself off, or will
        raise RuntimeError(f"servo {servo} reports a hardware error (overload, overheating or supply voltage): "
                           "support the arm, switch its power off and on, and find the cause before running again")
    return body[2:]


def read_register(port, servo, register):
    address, size = register
    port.reset_input_buffer()
    port.write(packet(servo, READ, address.to_bytes(2, "little") + size.to_bytes(2, "little")))
    data = _reply(port, servo)
    return None if data is None or len(data) < size else int.from_bytes(data[:size], "little")


def write_register(port, servo, register, value):
    address, size = register
    port.reset_input_buffer()
    port.write(packet(servo, WRITE, address.to_bytes(2, "little") + (value % (1 << 8 * size)).to_bytes(size, "little")))
    _reply(port, servo)


def read_positions(port, servos):
    """All positions from one sync read, signed (extended position mode); None for a missing answer."""
    address, size = PRESENT_POSITION
    port.reset_input_buffer()
    port.write(packet(EVERYONE, SYNC_READ, address.to_bytes(2, "little") + size.to_bytes(2, "little") + bytes(servos)))
    result = []
    for servo in servos:
        data = _reply(port, servo)
        result.append(None if data is None or len(data) < size else int.from_bytes(data[:size], "little", signed=True))
    return result


def write_goals(port, servos, goals):
    address, size = GOAL_POSITION
    data = b"".join(bytes([s]) + (int(g) % (1 << 32)).to_bytes(size, "little") for s, g in zip(servos, goals))
    port.write(packet(EVERYONE, SYNC_WRITE, address.to_bytes(2, "little") + size.to_bytes(2, "little") + data))


class Dynamixel:
    """Dynamixel X-series servos for `record.Arm` (Koch v1.1 follower by default)."""

    name, baud, zero, poses = "dynamixel", 1_000_000, KOCH_ZERO, KOCH_POSES
    registers = {"min": MIN_LIMIT, "max": MAX_LIMIT, "torque": TORQUE_ENABLE, "goal": GOAL_POSITION, "temperature": TEMPERATURE}
    read_positions = staticmethod(read_positions)
    write_goals = staticmethod(write_goals)

    def read(self, port, servo, what):
        return read_register(port, servo, self.registers[what])

    def write(self, port, servo, what, value):
        write_register(port, servo, self.registers[what], value)

    def power_on(self, port, servo):
        """Nothing to set: the firmware profile is read and kept (`settings`), not changed."""

    def settings(self, port, servos):
        """Model, modes and the firmware profile of each servo, to keep with the logs. Profile
        Acceleration and Velocity shape every move in the firmware, as the Feetech acceleration
        limit does; 0 means no profile. Refuses servos that are not in a position mode."""
        rows = []
        for servo in servos:
            row = {"servo": servo}
            for key, register in (("model", MODEL), ("operating_mode", OPERATING_MODE), ("drive_mode", DRIVE_MODE),
                                  ("profile_acceleration", PROFILE_ACCELERATION), ("profile_velocity", PROFILE_VELOCITY)):
                row[key] = read_register(port, servo, register)
            if row["operating_mode"] not in POSITION_MODES:
                raise RuntimeError(f"servo {servo} is in operating mode {row['operating_mode']}, not a position mode: "
                                   "set the arm up with LeRobot first")
            rows.append(row)
        return rows
