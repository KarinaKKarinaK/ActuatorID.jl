"""The recorder against a simulated Feetech bus that answers the real STS3215 packets. No arm needed.

    python python/test_record.py
"""
import tempfile
import time
from pathlib import Path

import numpy as np

import actuatorid.record as rec

time.sleep = lambda seconds: None  # the simulated servos move at once; no need to wait for them


class Bus:
    """Six servos that go straight to their goal, except a `stuck` one that never moves. After
    `silent` commands to the whole arm it answers nothing more, as when its power is cut, or
    nothing to the next `lost` requests if that is given."""

    def __init__(self, stuck=None, limits=(500, 3600), silent=None, lost=10**9):
        self.silent, self.lost, self.sent_after, self.heat = silent, lost, 0, 30
        self.acceleration = {s: 0 for s in range(1, 7)}
        self.position = {s: 2048 for s in range(1, 7)}
        self.torque = {s: 0 for s in range(1, 7)}
        self.limits, self.stuck, self.out, self.closed = limits, stuck, b"", False

    def reset_input_buffer(self):
        self.out = b""

    def close(self):
        self.closed = True

    def read(self, count):
        data, self.out = self.out[:count], self.out[count:]
        return data

    def status(self, servo, data=b""):
        body = bytes([servo, len(data) + 2, 0]) + data
        return b"\xff\xff" + body + bytes([(~sum(body)) & 0xFF])

    def goal(self, servo, count):
        assert self.limits[0] <= count <= self.limits[1], f"servo {servo} sent to {count}, outside its limits"
        if self.torque[servo] and servo != self.stuck:
            self.position[servo] = count

    def write(self, frame):
        if self.silent is not None and self.silent <= 0 and self.lost > 0:
            self.sent_after += frame[4] == rec.SYNC_WRITE
            self.lost -= frame[4] != rec.SYNC_WRITE
            return
        assert frame[:2] == b"\xff\xff" and (~sum(frame[2:-1])) & 0xFF == frame[-1], "bad checksum"
        servo, instruction, params = frame[2], frame[4], frame[5:-1]
        if instruction == rec.READ:
            address, size = params
            value = {rec.PRESENT_POSITION: self.position[servo], rec.MIN_LIMIT: self.limits[0], rec.MAX_LIMIT: self.limits[1],
                     rec.TORQUE_ENABLE: self.torque[servo], rec.TEMPERATURE: self.heat}[address]
            self.out += self.status(servo, value.to_bytes(size, "little"))
        elif instruction == rec.WRITE:
            address, value = params[0], int.from_bytes(params[1:], "little")
            if address == rec.TORQUE_ENABLE:
                self.torque[servo] = value
            elif address == rec.ACCELERATION:
                self.acceleration[servo] = value
            elif address == rec.GOAL_POSITION:
                assert servo == self.stuck or abs(value - self.position[servo]) < 20, "a slow move must not jump"
                self.goal(servo, value)
            self.out += self.status(servo)
        elif instruction == rec.SYNC_READ:
            for s in params[2:]:  # position, then speed 0, load 0.1, 7.4 V, temperature, then current 0.065 A
                full = self.position[s].to_bytes(2, "little") + bytes([0, 0, 100, 0, 74, self.heat, 0, 0, 0, 0, 0, 10, 0])
                self.out += self.status(s, full[: params[1]])
        elif instruction == rec.SYNC_WRITE:
            self.silent = None if self.silent is None else self.silent - 1
            for i in range(2, len(params), 3):
                self.goal(params[i], int.from_bytes(params[i + 1 : i + 3], "little"))


plan = [("mid", "steps", 0.3, 0.2), ("high", "random1", 0.25, 0.2), ("side", "random2", 0.25, 0.2)]
with tempfile.TemporaryDirectory() as folder:
    bus = Bus()
    paths = rec.record(None, folder, plan=plan, serial_port=bus, telemetry=True)
    assert [p.name for p in paths] == ["mid_steps.csv", "high_random1.csv", "side_random2.csv"]
    heat = (Path(folder) / "temperatures.csv").read_text().splitlines()
    assert heat[0].startswith("log,start_") and [h.split(",")[0] for h in heat[1:]] == [p.name for p in paths]
    log = np.genfromtxt(paths[0], delimiter=",", names=True)
    assert len(log) > 10 and log.dtype.names[1] == "command_shoulder_pan" and log.dtype.names[12] == "angle_gripper" and log.dtype.names[13] == "t_read" and (log["t_read"] >= log["t"]).all()
    # telemetry from the same read: speed, load, voltage, current and temperature of every joint
    assert log.dtype.names[-1] == "temperature_gripper" and (log["temperature_elbow_flex"] == 30).all()
    assert np.allclose(log["load_wrist_flex"], 0.1) and np.allclose(log["voltage_shoulder_pan"], 7.4) and np.allclose(log["current_gripper"], 0.065)
    # angles from the model's zero: the elbow sits near the mid pose, 2500 counts
    assert abs(np.median(log["angle_elbow_flex"]) - (2500 - 2048) * rec.TO_RAD) < 0.35
    assert np.allclose(log["command_shoulder_pan"], log["angle_shoulder_pan"])  # these servos follow exactly
    assert all(a == 254 for a in bus.acceleration.values())  # as LeRobot runs the arm
    assert all(t == 0 for t in bus.torque.values()) and all(p == 2048 for p in bus.position.values()) and bus.closed

    # a pose outside a servo's limits is moved inside them, leaving room for the move
    bus = Bus(limits=(1000, 2400))
    rec.record(None, folder, plan=plan[:1], serial_port=bus)  # Bus.goal fails on any count outside the limits

    # a joint that is held back stops the recording, and the arm still goes home and switches off
    bus = Bus(stuck=3)
    try:
        rec.record(None, folder, plan=plan, serial_port=bus)
        raise AssertionError("a stuck servo must stop the recording")
    except RuntimeError as error:
        assert "servo 3 is held back" in str(error)
    assert all(t == 0 for t in bus.torque.values()) and bus.position[2] == 2048 and bus.closed

    # an arm that stops answering is not commanded blindly
    bus = Bus(silent=5)
    try:
        rec.record(None, folder, plan=plan, serial_port=bus)
        raise AssertionError("a silent arm must stop the recording")
    except RuntimeError as error:
        assert "stopped answering" in str(error)
    assert bus.sent_after < 12 and bus.closed

    # if it answers again, it still goes home slowly (Bus.write fails on a jump) and switches off
    bus = Bus(silent=5, lost=13)
    try:
        rec.record(None, folder, plan=plan, serial_port=bus)
    except RuntimeError as error:
        assert "stopped answering" in str(error)
    assert all(t == 0 for t in bus.torque.values()) and all(p == 2048 for p in bus.position.values())

    # a motor that is too hot: stop, go back and switch off
    bus = Bus()
    bus.heat = rec.TOO_HOT
    try:
        rec.record(None, folder, plan=plan, serial_port=bus)
        raise AssertionError("a hot motor must stop the recording")
    except RuntimeError as error:
        assert "cool down" in str(error)
    assert not any(bus.torque.values()) and bus.closed

    # motors left on by an interrupted run: the resting pose is unknown, so nothing moves
    bus = Bus()
    bus.torque[3] = 1
    try:
        rec.record(None, folder, plan=plan, serial_port=bus)
        raise AssertionError("an arm that is already powered must be refused")
    except RuntimeError as error:
        assert "already on" in str(error)
    assert bus.torque[3] == 1 and bus.closed

# a LeRobot calibration, as lerobot-calibrate writes it (draccus, indent 4), read without LeRobot
import json  # noqa: E402
import os  # noqa: E402

import actuatorid.calibrate as cal  # noqa: E402
from actuatorid.lerobot import calibration_file, range_degrees, read_calibration  # noqa: E402

REAL = {"shoulder_pan": (1, -1475, 769, 3313), "shoulder_lift": (2, 1259, 813, 3207), "elbow_flex": (3, -1028, 862, 3088),
        "wrist_flex": (4, 1022, 869, 3229), "wrist_roll": (5, -1563, 0, 4095), "gripper": (6, 1414, 2016, 3409)}


def lerobot_json(path, motors):
    path.parent.mkdir(parents=True, exist_ok=True)
    table = {name: {"id": i, "drive_mode": 0, "homing_offset": h, "range_min": low, "range_max": high} for name, (i, h, low, high) in motors.items()}
    path.write_text(json.dumps(table, indent=4))


with tempfile.TemporaryDirectory() as home:
    root = Path(home) / "calibration"
    lerobot_json(root / "robots" / "so_follower" / "my_arm.json", REAL)  # LeRobot 0.6 and newer
    lerobot_json(root / "teleoperators" / "so101_leader" / "old_leader.json", REAL)  # LeRobot 0.4 and older
    os.environ["HF_LEROBOT_CALIBRATION"] = str(root)
    path = calibration_file("so101_follower", "my_arm")
    assert path == root / "robots" / "so_follower" / "my_arm.json"
    assert calibration_file("so101_leader", "old_leader").parent.name == "so101_leader"
    os.environ.pop("HF_LEROBOT_CALIBRATION")
    os.environ["HF_HOME"] = home  # then $HF_HOME/lerobot/calibration
    (Path(home) / "lerobot").mkdir()
    root.rename(Path(home) / "lerobot" / "calibration")
    assert calibration_file("so100_follower", "my_arm").name == "my_arm.json"
    try:
        calibration_file("so101_follower", "nobody")
        raise AssertionError("a missing calibration must be an error")
    except FileNotFoundError as error:
        assert "lerobot-calibrate" in str(error)
    os.environ.pop("HF_HOME")
    calibration = read_calibration(Path(home) / "lerobot" / "calibration" / "robots" / "so_follower" / "my_arm.json", rec.NAMES)
    assert list(calibration) == rec.NAMES and calibration["gripper"]["range_min"] == 2016
    assert abs(range_degrees(calibration)[4] - 359.9) < 0.1  # wrist_roll spans the whole turn

    bad = Path(home) / "bad.json"
    for change, message in [({"gripper": (6, 0, 3409, 2016)}, "not below"), ({"elbow": REAL["elbow_flex"]}, "no joint elbow_flex")]:
        motors = {k: v for k, v in REAL.items() if not (k == "elbow_flex" and "elbow" in change)} | change
        lerobot_json(bad, motors)
        try:
            read_calibration(bad, rec.NAMES)
            raise AssertionError(message)
        except ValueError as error:
            assert message in str(error), error

    # the recorder takes the ids from it and checks the limits stored in each servo against it
    same = {name: (i, h, 500, 3600) for name, (i, h, _, _) in REAL.items()}
    lerobot_json(Path(home) / "same.json", same)
    bus = Bus()
    paths = rec.record(None, home + "/logs", plan=plan[:1], serial_port=bus, calibration=read_calibration(Path(home) / "same.json", rec.NAMES))
    assert len(paths) == 1 and bus.closed and not any(bus.torque.values())
    bus = Bus()
    try:
        rec.record(None, home + "/logs", plan=plan[:1], serial_port=bus, calibration=calibration)
        raise AssertionError("limits that differ from the calibration must stop the recording")
    except RuntimeError as error:
        assert "stores limits 500 to 3600, the LeRobot calibration has 769 to 3313" in str(error)
    assert not any(bus.torque.values()) and all(p == 2048 for p in bus.position.values()) and bus.closed  # nothing moved

    # actuatorid-calibrate --lerobot-id finds it and hands it to the recorder
    seen = {}

    def fake_record(port, folder, names, servos, calibration):
        seen.update(names=names, calibration=calibration)
        raise RuntimeError("stop here")

    real_record, rec.record = rec.record, fake_record
    try:
        cal.main(["--record", "/dev/null", "--lerobot-id", "same", "--calibration-dir", home, "--out", home + "/x", "--yes"])
    except SystemExit as exit:
        assert exit.code == 1
    rec.record = real_record
    assert seen["names"] == rec.NAMES and seen["calibration"]["shoulder_pan"]["range_max"] == 3600
    try:
        cal.main(["--record", "/dev/null", "--lerobot-id", "nobody", "--calibration-dir", home, "--out", home + "/x", "--yes"])
        raise AssertionError("a missing calibration must stop the command")
    except SystemExit as exit:
        assert exit.code == 2

print("record: plan, limits, a stuck joint, a silent arm, a hot motor, home and power off, LeRobot calibration check out")
