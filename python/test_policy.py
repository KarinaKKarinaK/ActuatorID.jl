"""The reach policy: its file, the simulation, and the real-arm path against a simulated Feetech bus. No arm needed.

    python python/test_policy.py
"""
import contextlib
import io
import tempfile
import time
from pathlib import Path

import numpy as np

import actuatorid.policy as P
import actuatorid.record as rec
from actuatorid import ui

time.sleep = lambda seconds: None  # the simulated servos move at once; no need to wait for them


class Bus:
    """Six STS3215 servos that go straight to their goal (a `stuck` one never moves), as in test_record.py,
    with a Torque_Limit register. After `interrupt` goal writes to the whole arm it raises KeyboardInterrupt, as Ctrl-C."""

    def __init__(self, stuck=None, limits=(500, 3600), heat=30, interrupt=None):
        self.position = {s: 2048 for s in range(1, 7)}
        self.torque = {s: 0 for s in range(1, 7)}
        self.torque_limit = {s: 1000 for s in range(1, 7)}
        self.limits, self.stuck, self.heat, self.interrupt = limits, stuck, heat, interrupt
        self.out, self.closed, self.writes, self.limit_while_on = b"", False, 0, set()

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
        if self.torque[servo]:
            self.limit_while_on.add(self.torque_limit[servo])
            if servo != self.stuck:
                self.position[servo] = count

    def write(self, frame):
        assert frame[:2] == b"\xff\xff" and (~sum(frame[2:-1])) & 0xFF == frame[-1], "bad checksum"
        servo, instruction, params = frame[2], frame[4], frame[5:-1]
        if instruction == rec.READ:
            address, size = params
            value = {rec.PRESENT_POSITION: self.position[servo], rec.MIN_LIMIT: self.limits[0], rec.MAX_LIMIT: self.limits[1],
                     rec.TORQUE_ENABLE: self.torque[servo], rec.TEMPERATURE: self.heat, P.TORQUE_LIMIT_REGISTER: self.torque_limit[servo]}[address]
            self.out += self.status(servo, value.to_bytes(size, "little"))
        elif instruction == rec.WRITE:
            address, value = params[0], int.from_bytes(params[1:], "little")
            if address == rec.TORQUE_ENABLE:
                self.torque[servo] = value
            elif address == P.TORQUE_LIMIT_REGISTER:
                self.torque_limit[servo] = value
            elif address == rec.GOAL_POSITION:
                assert servo == self.stuck or abs(value - self.position[servo]) < 20, "a slow move must not jump"
                self.goal(servo, value)
            self.out += self.status(servo)
        elif instruction == rec.SYNC_READ:
            for s in params[2:]:
                full = self.position[s].to_bytes(2, "little") + bytes([0, 0, 100, 0, 74, self.heat, 0, 0, 0, 0, 0, 10, 0])
                self.out += self.status(s, full[: params[1]])
        elif instruction == rec.SYNC_WRITE:
            self.writes += 1
            if self.interrupt is not None and self.writes >= self.interrupt:
                self.interrupt = None
                raise KeyboardInterrupt
            for i in range(2, len(params), 3):
                self.goal(params[i], int.from_bytes(params[i + 1 : i + 3], "little"))


def at_rest(bus):
    """Every servo back where it started, torque off, Torque_Limit as it was, port closed."""
    return (all(t == 0 for t in bus.torque.values()) and all(p == 2048 for p in bus.position.values())
            and all(v == 1000 for v in bus.torque_limit.values()) and bus.closed)


# the shipped weights: small, the right shape, and round-trip through save and load
net = P.MLP.load()
assert P.WEIGHTS.stat().st_size < 200_000 and net.sizes == list(P.SIZES) and 1000 < net.size < 5000, (P.WEIGHTS.stat().st_size, net.size)
with tempfile.TemporaryDirectory() as folder:
    net.save(Path(folder) / "copy.npz")
    again = P.MLP.load(Path(folder) / "copy.npz")
    x = np.linspace(-1, 1, P.SIZES[0])
    assert np.allclose(again(x), net(x), atol=1e-5)
assert np.all(P.MLP(P.SIZES, seed=0)(x) == 0)  # untrained: adds nothing to the reference

# targets: poses by name, six angles, nothing outside the trained box
assert np.allclose(P.parse_target("mid"), P.MID) and np.allclose(P.parse_target("0,-1,0.7,0,0,1"), [0, -1, 0.7, 0, 0, 1])
for bad in ("0,0,0", "1,2,3,4,5,x", "0,-1,0.7,0,0,3"):
    try:
        P.parse_target(bad)
        raise AssertionError(f"{bad} must be refused")
    except ui.UserError:
        pass

# the reference is smooth and ends on the target; no command step is larger than STEP
reach = P.Reach(None, P.MID, P.pose("high"))
ref, speed = reach.reference(0.0)
assert np.allclose(ref, P.MID) and np.allclose(speed, 0) and np.allclose(reach.reference(reach.duration)[0], P.pose("high"))

# in MuJoCo with the fitted values, the trained policy ends closer to the target than the reference alone
from actuatorid.models import resolve  # noqa: E402

sim = P.Sim(resolve("so101"))
rng = np.random.default_rng(7)
mine, plain = [], []
for start, target in P.draw(rng, 4):
    found = P.metrics(target, *sim.rollout(net, start, target))
    mine.append(found["max_final"])
    plain.append(P.metrics(target, *sim.rollout(None, start, target))["max_final"])
    assert found["step"] <= P.STEP + 1e-9
assert np.mean(mine) < np.mean(plain), (mine, plain)

# dry run: the port is not opened and nothing is sent
bus = Bus()
text = io.StringIO()
final = P.run_arm("/dev/ttyACM0", P.pose("high"), net=net, go=False, serial_port=bus, out=lambda s: text.write(s + "\n"))
assert "dry run: nothing sent" in text.getvalue() and bus.out == b"" and bus.writes == 0 and not bus.closed and not any(bus.torque.values())
assert len(final) == 6

# --go on the simulated bus: reaches the target, with the lower torque limit, and ends at rest
bus = Bus()
final = P.run_arm(None, P.pose("high"), net=net, go=True, serial_port=bus)
assert final.max() < P.REACH and bus.writes > P.RATE and bus.limit_while_on == {P.TORQUE_LIMIT} and at_rest(bus), (final, bus.limit_while_on)

# a target past a servo's stored limits is kept inside them (Bus.goal fails otherwise)
bus = Bus(limits=(1000, 3000))
P.run_arm(None, P.parse_target("0.7,-0.9,0.7,0,0,1"), net=net, go=True, serial_port=bus)
assert at_rest(bus)

# a joint that is held back, a hot motor, Ctrl-C: stop, go back slowly, torque off, limit restored
for bus, words in ((Bus(stuck=3), "held back"), (Bus(heat=rec.TOO_HOT), "cool down"), (Bus(interrupt=20), None)):
    try:
        P.run_arm(None, P.pose("high"), net=net, go=True, serial_port=bus)
        raise AssertionError("the run must stop")
    except RuntimeError as error:
        assert words and words in str(error), error
    except KeyboardInterrupt:
        assert words is None
    assert all(t == 0 for t in bus.torque.values()) and all(v == 1000 for v in bus.torque_limit.values()) and bus.closed
    assert bus.stuck or all(p == 2048 for p in bus.position.values())

# the command line: sim reports the error, run without --go is a dry run
for argv, words in ((["sim", "--target", "high"], "final error"), (["run", "/dev/ttyACM0", "--target", "side"], "dry run")):
    text = io.StringIO()
    with contextlib.redirect_stdout(text):
        assert P.main(argv) == 0
    assert words in text.getvalue(), text.getvalue()

# --weights none: the reference path alone, the baseline the policy is compared with
text = io.StringIO()
with contextlib.redirect_stdout(text):
    assert P.main(["run", "/dev/null", "--target", "high", "--weights", "none"]) == 0  # dry run: nothing opened
assert "simulated final error" in text.getvalue(), text.getvalue()

print("test_policy: ok")
