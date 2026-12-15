"""The recorder against a simulated Dynamixel X-series bus that answers real Protocol 2.0 packets. No arm needed.

    python python/test_record_dynamixel.py
"""
import tempfile
import time
from pathlib import Path

import numpy as np

import actuatorid.dynamixel as dxl
import actuatorid.record as rec

time.sleep = lambda seconds: None  # the simulated servos move at once; no need to wait for them

# the packets of the ROBOTIS e-manual (Protocol 2.0): ping id 1, and read 4 bytes at 132 from id 1
assert dxl.packet(1, dxl.PING) == bytes.fromhex("FFFFFD0001030001194E")
assert dxl.packet(1, dxl.READ, bytes.fromhex("84000400")) == bytes.fromhex("FFFFFD0001070002840004001D15")
assert dxl.unstuff(dxl.stuff(b"\x01\xff\xff\xfd\x02")) == b"\x01\xff\xff\xfd\x02" and dxl.stuff(b"\xff\xff\xfd") == b"\xff\xff\xfd\xfd"


class Bus:
    """Six X-series servos that go straight to their goal, except a `stuck` one that never moves.
    After `silent` commands to the whole arm it answers nothing more, as when its power is cut,
    or nothing to the next `lost` requests if that is given."""

    def __init__(self, stuck=None, limits=(500, 3600), silent=None, lost=10**9, mode=4):
        self.silent, self.lost, self.sent_after, self.heat, self.alert = silent, lost, 0, 30, 0
        self.position = {s: 2047 for s in range(1, 7)}
        self.torque = {s: 0 for s in range(1, 7)}
        self.mode = {s: mode for s in range(1, 7)}
        self.mode[6] = 5  # the gripper, current-based position as LeRobot sets it
        self.limits, self.stuck, self.out, self.closed, self.profile_writes = limits, stuck, b"", False, 0

    def reset_input_buffer(self):
        self.out = b""

    def close(self):
        self.closed = True

    def read(self, count):
        data, self.out = self.out[:count], self.out[count:]
        return data

    def status(self, servo, data=b""):
        body = dxl.stuff(bytes([dxl.STATUS, self.alert]) + data)
        frame = dxl.HEADER + bytes([servo]) + (len(body) + 2).to_bytes(2, "little") + body
        return frame + dxl.crc16(frame).to_bytes(2, "little")

    def register(self, servo, address):
        return {dxl.PRESENT_POSITION[0]: self.position[servo] % (1 << 32), dxl.MIN_LIMIT[0]: self.limits[0], dxl.MAX_LIMIT[0]: self.limits[1],
                dxl.TORQUE_ENABLE[0]: self.torque[servo], dxl.TEMPERATURE[0]: self.heat, dxl.OPERATING_MODE[0]: self.mode[servo],
                dxl.MODEL[0]: 1060 if servo < 3 else 1200, dxl.DRIVE_MODE[0]: 0, dxl.PROFILE_ACCELERATION[0]: 0, dxl.PROFILE_VELOCITY[0]: 0}[address]

    def goal(self, servo, count):
        count = count - (1 << 32) if count >= 1 << 31 else count
        assert self.limits[0] <= count <= self.limits[1], f"servo {servo} sent to {count}, outside its limits"
        if self.torque[servo] and servo != self.stuck:
            self.position[servo] = count

    def write(self, frame):
        assert frame[:4] == dxl.HEADER and dxl.crc16(frame[:-2]) == int.from_bytes(frame[-2:], "little"), "bad packet"
        assert int.from_bytes(frame[5:7], "little") == len(frame) - 7, "bad length"
        servo, body = frame[4], dxl.unstuff(frame[7:-2])
        instruction, params = body[0], body[1:]
        if self.silent is not None and self.silent <= 0 and self.lost > 0:
            self.sent_after += instruction == dxl.SYNC_WRITE
            self.lost -= instruction != dxl.SYNC_WRITE
            return
        address, size = int.from_bytes(params[:2], "little"), int.from_bytes(params[2:4], "little")
        if instruction == dxl.READ:
            self.out += self.status(servo, self.register(servo, address).to_bytes(size, "little"))
        elif instruction == dxl.WRITE:
            value = int.from_bytes(params[2:], "little")
            if address == dxl.TORQUE_ENABLE[0]:
                self.torque[servo] = value
            elif address in (dxl.PROFILE_ACCELERATION[0], dxl.PROFILE_VELOCITY[0]):
                self.profile_writes += 1
            elif address == dxl.GOAL_POSITION[0]:
                signed = value - (1 << 32) if value >= 1 << 31 else value
                assert servo == self.stuck or abs(signed - self.position[servo]) < 20, "a slow move must not jump"
                self.goal(servo, value)
            self.out += self.status(servo)
        elif instruction == dxl.SYNC_READ:
            assert servo == dxl.EVERYONE and (address, size) == dxl.PRESENT_POSITION
            for s in params[4:]:
                self.out += self.status(s, (self.position[s] % (1 << 32)).to_bytes(4, "little"))
        elif instruction == dxl.SYNC_WRITE:
            assert servo == dxl.EVERYONE and (address, size) == dxl.GOAL_POSITION
            self.silent = None if self.silent is None else self.silent - 1
            for i in range(4, len(params), 5):
                self.goal(params[i], int.from_bytes(params[i + 1 : i + 5], "little"))


def stopped(bus, message, plan_part=None):
    try:
        rec.record(None, folder, plan=plan_part or plan, serial_port=bus, servos="dynamixel")
    except RuntimeError as error:
        assert message in str(error), str(error)
        return
    raise AssertionError(f"expected the recording to stop with: {message}")


plan = [("mid", "steps", 0.3, 0.2), ("high", "random1", 0.25, 0.2), ("side", "random2", 0.25, 0.2)]
with tempfile.TemporaryDirectory() as folder:
    bus = Bus()
    paths = rec.record(None, folder, plan=plan, serial_port=bus, servos="dynamixel")
    assert [p.name for p in paths] == ["mid_steps.csv", "high_random1.csv", "side_random2.csv"]
    heat = (Path(folder) / "temperatures.csv").read_text().splitlines()
    assert heat[0].startswith("log,start_") and [h.split(",")[0] for h in heat[-3:]] == [p.name for p in paths]
    servos = (Path(folder) / "servos.csv").read_text().splitlines()
    assert servos[0] == "servo,model,operating_mode,drive_mode,profile_acceleration,profile_velocity" and servos[6] == "6,1200,5,0,0,0"
    assert bus.profile_writes == 0  # the firmware profile is kept as the arm has it
    log = np.genfromtxt(paths[0], delimiter=",", names=True)
    assert len(log) > 10 and log.dtype.names[1] == "command_shoulder_pan" and log.dtype.names[-2] == "angle_gripper" and log.dtype.names[-1] == "t_read" and (log["t_read"] >= log["t"]).all()
    assert abs(np.median(log["angle_shoulder_pan"])) < 0.35  # angles from the Koch zero, count 2047
    assert np.allclose(log["command_shoulder_pan"], log["angle_shoulder_pan"])
    assert all(t == 0 for t in bus.torque.values()) and all(p == 2047 for p in bus.position.values()) and bus.closed

    # a pose outside a servo's limits is moved inside them, leaving room for the move
    rec.record(None, folder, plan=plan[1:2], serial_port=Bus(limits=(1900, 2200)), servos="dynamixel")

    # a joint that is held back stops the recording, and the arm still goes home and switches off
    bus = Bus(stuck=3)
    stopped(bus, "servo 3 is held back")
    assert all(t == 0 for t in bus.torque.values()) and bus.position[2] == 2047 and bus.closed

    # an arm that stops answering is not commanded blindly
    bus = Bus(silent=5)
    stopped(bus, "stopped answering")
    assert bus.sent_after < 12 and bus.closed

    # if it answers again, it still goes home slowly (Bus.write fails on a jump) and switches off
    bus = Bus(silent=5, lost=13)
    try:
        rec.record(None, folder, plan=plan, serial_port=bus, servos="dynamixel")
    except RuntimeError as error:
        assert "stopped answering" in str(error)
    assert all(t == 0 for t in bus.torque.values()) and all(p == 2047 for p in bus.position.values())

    # a motor that is too hot: stop, go back and switch off
    bus = Bus()
    bus.heat = rec.TOO_HOT
    stopped(bus, "cool down")
    assert not any(bus.torque.values()) and bus.closed

    # motors left on by an interrupted run: the resting pose is unknown, so nothing moves
    bus = Bus()
    bus.torque[3] = 1
    stopped(bus, "already on")
    assert bus.torque[3] == 1 and bus.closed

    # a servo not in a position mode (here velocity mode) is refused before anything moves
    bus = Bus(mode=1)
    stopped(bus, "not a position mode")
    assert not any(bus.torque.values()) and bus.closed

    # a servo with a hardware alert (overload, heat, voltage) stops the recording
    bus = Bus()
    bus.alert = 0x80
    stopped(bus, "hardware error")
    assert bus.closed

    # negative counts (extended position mode) are read as negative
    bus = Bus(limits=(-500, 500))
    bus.position = {s: -100 for s in range(1, 7)}
    assert dxl.read_positions(bus, [1, 2]) == [-100, -100]

# actuatorid-calibrate --servos dynamixel records with the Koch joint names and link data
import actuatorid.calibrate as cal  # noqa: E402

seen = {}


def fake_record(port, folder, names, servos):
    seen.update(names=names, servos=servos)
    raise RuntimeError("stop here")


rec.record = fake_record
try:
    cal.main(["--record", "/dev/null", "--servos", "dynamixel", "--out", "/nonexistent/x", "--yes"])
except SystemExit as exit:
    assert exit.code == 1
assert seen == {"servos": "dynamixel", "names": ["base_rotation", "pitch", "elbow", "wrist_pitch", "wrist_roll", "gripper"]}, seen

print("record, Dynamixel: packets, plan, limits, a stuck joint, a silent arm, a hot motor, modes, alerts, home and power off check out")
