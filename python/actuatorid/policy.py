"""A small pretrained reach policy for the SO-101, in MuJoCo and on the real follower. Plain numpy at run time.

    actuatorid policy sim --target high                      # MuJoCo, fitted follower values, reports the error
    actuatorid policy sim --target 0.3,-0.8,0.9,0.2,0,1 --viewer
    actuatorid policy run /dev/ttyACM0 --target high         # dry run: prints the goals it would send
    actuatorid policy run /dev/ttyACM0 --target high --go    # moves the arm

The arm moves from a start pose to a target joint configuration. A minimum-jerk path (peak speed
0.8 rad/s) is the reference, and a small MLP (37 inputs, two hidden layers of 32, 6 outputs, 2,470
weights) adds a bounded correction to each command, learned in MuJoCo with the library:sts3215-follower
values (firmware ramp, delay) and domain randomization (benchmark/train_reach.py,
benchmark/results/reach_policy.md). Angles are in radians from the model's zero, as the loggers
write them; a target outside the box the policy was trained on is refused.

On the arm the policy uses `actuatorid.record.Arm`: the servos' stored position limits, a slow
approach to the start pose, a stop when a joint is held back, a motor reaches 55 C or the arm stops
answering, and at the end, after an error or on Ctrl-C, a slow move back to where it was and torque
off. It also lowers each servo's torque limit (RAM, restored at the end) and caps each command step.
Without --go nothing is sent and the port is not opened.
"""

import math
import signal as interrupts
import sys
import time
from pathlib import Path

import numpy as np

from . import ui
from .record import NAMES, POSES, TO_RAD, ZERO

WEIGHTS = Path(__file__).parent / "policies" / "so101_reach.npz"
VALUES = "library:sts3215-follower"
RATE, TIMESTEP = 50, 0.002              # policy ticks per second, MuJoCo timestep
SPEED, SETTLE = 0.8, 1.0                # rad/s peak speed of the reference, s held at the target after it
REACH = 0.2                             # rad, largest correction the policy adds to the reference
STEP = 0.05                             # rad, largest change of a command from one tick to the next
MID = np.array([(c - ZERO[s - 1]) * TO_RAD for s, c in sorted(POSES["mid"])])
BOX = np.array([0.8, 0.5, 0.5, 0.6, 0.8, 0.4])  # rad either side of MID: where starts and targets were drawn in training
SCALE_IN = (0.1, 0.5, 2.0, 1.0, REACH, 1.0)    # sizes of: reference error, target error, speed, reference speed, last correction, angle - MID
SUCCESS = 0.01                          # rad: a reach succeeds when every joint ends within this of the target
TORQUE_LIMIT = 800                      # of 1000: STS3215 Torque_Limit (RAM) while the policy runs
TORQUE_LIMIT_REGISTER = 48


def pose(name):
    """Joint angles (rad, model zero) of a named pose in `actuatorid.record.POSES`: "mid", "high" or "side"."""
    return np.array([(c - ZERO[s - 1]) * TO_RAD for s, c in sorted(POSES[name])])


def parse_target(text):
    """A pose name or six comma-separated angles in rad; raises ui.UserError outside the trained box."""
    if text in POSES:
        target = pose(text)
    else:
        try:
            target = np.array([float(v) for v in text.split(",")])
        except ValueError:
            target = np.zeros(0)
        if len(target) != len(NAMES):
            raise ui.UserError(f"--target {text!r}: give a pose ({', '.join(POSES)}) or {len(NAMES)} angles in rad, comma-separated",
                               f"joints in order: {', '.join(NAMES)}")
    outside = [f"{n} {t:+.3f} (trained on {lo:+.3f} to {hi:+.3f})" for n, t, lo, hi in zip(NAMES, target, MID - BOX, MID + BOX) if not lo <= t <= hi]
    if outside:
        raise ui.UserError("target outside the range the policy was trained on: " + "; ".join(outside), "pick a target inside it")
    return target


class MLP:
    """tanh MLP, numpy only: `MLP.load(path)(inputs)`. Parameters are a flat vector for training."""

    def __init__(self, sizes, params=None, seed=0):
        self.sizes = list(sizes)
        self.shapes = [s for a, b in zip(self.sizes[:-1], self.sizes[1:]) for s in ((b, a), (b,))]
        if params is None:  # hidden layers random, output layer zero: an untrained policy adds nothing
            rng, parts = np.random.default_rng(seed), []
            for k, (a, b) in enumerate(zip(self.sizes[:-1], self.sizes[1:])):
                scale = 0.0 if k == len(self.sizes) - 2 else 1 / math.sqrt(a)
                parts += [scale * rng.standard_normal(a * b), np.zeros(b)]
            params = np.concatenate(parts)
        self.set(params)

    @property
    def size(self):
        return sum(int(np.prod(s)) for s in self.shapes)

    def set(self, params):
        self.params = np.asarray(params, dtype=float).ravel()
        if len(self.params) != self.size:
            raise ValueError(f"{len(self.params)} parameters for sizes {self.sizes}, need {self.size}")
        cut = np.cumsum([0] + [int(np.prod(s)) for s in self.shapes])
        self.layers = [self.params[a:b].reshape(s) for a, b, s in zip(cut[:-1], cut[1:], self.shapes)]
        return self

    def __call__(self, x):
        for k in range(0, len(self.layers), 2):
            x = np.tanh(self.layers[k] @ x + self.layers[k + 1])
        return x

    @classmethod
    def load(cls, path=WEIGHTS):
        with np.load(path) as file:
            return cls(file["sizes"], file["params"])

    def save(self, path, **notes):
        np.savez_compressed(path, sizes=np.array(self.sizes), params=self.params.astype(np.float32), **notes)


SIZES = (6 * len(SCALE_IN) + 1, 32, 32, 6)


class Reach:
    """Commands from measured angles for one reach, the same code in MuJoCo and on the arm.

    `Reach(net, start, target)(now, angles)` returns the six position commands (rad) at time `now`
    (s from the start of the reach); `net=None` sends the reference alone.
    """

    def __init__(self, net, start, target, speed=SPEED):
        self.net, self.start, self.target = net, np.asarray(start, float), np.asarray(target, float)
        self.duration = max(1.0, 1.875 * np.max(np.abs(self.target - self.start)) / speed)  # min-jerk peak speed is 1.875 x mean
        self.last_angles, self.last_time = None, None
        self.correction, self.command = np.zeros(len(NAMES)), self.start.copy()

    def reference(self, now):
        """Minimum-jerk path from start to target: angles and speeds."""
        s = min(max(now / self.duration, 0.0), 1.0)
        shape, slope = 10 * s**3 - 15 * s**4 + 6 * s**5, (30 * s**2 - 60 * s**3 + 30 * s**4) / self.duration
        return self.start + (self.target - self.start) * shape, (self.target - self.start) * slope

    def inputs(self, now, angles):
        angles = np.asarray(angles, dtype=float)
        dt = 0.0 if self.last_angles is None else max(now - self.last_time, 1e-3)
        speed = np.zeros(len(NAMES)) if self.last_angles is None else (angles - self.last_angles) / dt
        ref, ref_speed = self.reference(now)
        parts = [ref - angles, self.target - angles, speed, ref_speed, self.correction, angles - MID]
        x = np.concatenate([p / s for p, s in zip(parts, SCALE_IN)] + [[min(now / self.duration, 1.0)]])
        self.last_angles, self.last_time = angles, now
        return x, ref

    def __call__(self, now, angles):
        x, ref = self.inputs(now, angles)
        self.correction = np.zeros(len(NAMES)) if self.net is None else REACH * self.net(x)
        command = self.command + np.clip(ref + self.correction - self.command, -STEP, STEP)
        self.command = command
        return command.copy()


# --- MuJoCo -------------------------------------------------------------------------------------

class Sim:
    """The SO-101 model in MuJoCo, stock or with fitted values (firmware ramp and delay), ready for `rollout`.

    `values=None` is the stock model as downloaded. With values, the delay buffers are sized for
    `max_delay` so `randomize` can draw delays up to it per episode.
    """

    def __init__(self, xml, values=VALUES, max_delay=0.05):
        import mujoco

        from .sim import acceleration_limits, apply_values, load_values

        spec = mujoco.MjSpec.from_file(str(xml))
        spec.option.timestep = TIMESTEP
        spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
        self.values = None if values is None else load_values(values)
        if values is not None:
            apply_values(spec, {n: dict(j, delay=max(max_delay, j["delay"])) for n, j in self.values.items()})
        self.model = spec.compile()
        self.address = [self.model.jnt_qposadr[self.model.joint(n).id] for n in NAMES]
        self.motor = [self.model.actuator(n).id for n in NAMES]
        self.low, self.high = self.model.jnt_range[[self.model.joint(n).id for n in NAMES]].T
        self.nominal = None if values is None else acceleration_limits(values)
        self.acceleration = self.nominal
        if values is not None:
            self.set(self.values)

    def set(self, values, acceleration=None):
        """Put values ({joint: {...}}) and a ramp limit (rad/s^2, one or per joint) in place for the next rollout."""
        from .export import set_values

        set_values(self.model, values)
        self.acceleration = self.nominal if acceleration is None else np.broadcast_to(acceleration, (len(NAMES),)).astype(float)

    def rollout(self, net, start, target, duration=None, noise=0.0, rng=None):
        """Run one reach. Returns times, angles, commands and reference, one row per policy tick."""
        import mujoco

        from .sim import FirmwareRamp, prime

        data = mujoco.MjData(self.model)
        data.qpos[self.address] = start
        data.ctrl[self.motor] = start
        mujoco.mj_forward(self.model, data)
        prime(self.model, data)
        reach = Reach(net, start, target)
        duration = reach.duration + SETTLE if duration is None else duration
        ramp = None if self.acceleration is None else FirmwareRamp(self.acceleration, np.asarray(start, float), TIMESTEP)
        steps = round(1 / (RATE * TIMESTEP))
        rows = []
        for k in range(int(round(duration * RATE)) + 1):
            q = data.qpos[self.address].copy()
            seen = np.round(q / TO_RAD) * TO_RAD  # the servos report whole counts
            if noise:
                seen = seen + noise * rng.standard_normal(len(q))
            command = np.clip(reach(k / RATE, seen), self.low, self.high)
            reach.command = command
            rows.append((k / RATE, q, command, reach.reference(k / RATE)[0]))
            for _ in range(steps):
                data.ctrl[self.motor] = command if ramp is None else ramp(command)
                mujoco.mj_step(self.model, data)
        t, q, c, r = (np.array(x) for x in zip(*rows))
        return t, q, c, r


def metrics(target, t, angles, commands, reference):
    """Final error (rad, per joint: mean of the last 0.2 s), RMS error to the reference, and peak command step."""
    final = np.abs(np.mean(angles[t >= t[-1] - 0.2], axis=0) - target)
    return {"final": final, "max_final": float(final.max()), "success": bool(final.max() < SUCCESS),
            "tracking": float(np.sqrt(np.mean((angles - reference) ** 2))), "step": float(np.max(np.abs(np.diff(commands, axis=0))))}


def draw(rng, n):
    """`n` start and target pairs inside the training box."""
    return [(MID + rng.uniform(-BOX, BOX), MID + rng.uniform(-BOX, BOX)) for _ in range(n)]


# --- the real arm -------------------------------------------------------------------------------

def plan_counts(commands):
    """Goal counts of each servo for commands in rad (model zero)."""
    return [[round(z + c / TO_RAD) for c, z in zip(row, ZERO)] for row in commands]


def run_arm(port_name, target, start="mid", net=None, go=False, serial_port=None, torque_limit=TORQUE_LIMIT, out=print):
    """One reach on a real SO-101 follower, through `actuatorid.record.Arm` and its safety checks.

    Without `go` nothing is opened or sent: the reach is run in the fitted MuJoCo model from the
    start pose and the goal counts are printed. Returns the final error per joint (rad) of the arm
    (or of the simulation in a dry run).
    """
    from .record import TOO_HOT, Arm, Feetech, find

    net = MLP.load() if net is None else net
    begin = pose(start)
    if not go:
        from .models import resolve

        sim = Sim(resolve("so101"))
        t, q, c, r = sim.rollout(net, begin, target)
        counts = plan_counts(c)
        out(f"dry run: nothing sent, {port_name} not opened. Add --go to move the arm.")
        out(f"it would: switch on torque with Torque_Limit {torque_limit}/1000, move slowly to the {start} pose, "
            f"run the policy for {t[-1]:.1f} s at {RATE} Hz ({len(c)} goal writes), then go back slowly and switch off")
        every = max(1, len(c) // 10)
        out("t s     " + " ".join(f"{n[:11]:>11}" for n in NAMES))
        for k in list(range(0, len(c), every)) + [len(c) - 1]:
            out(f"{t[k]:5.2f}  " + " ".join(f"{v:11d}" for v in counts[k]))
        return metrics(target, t, q, c, r)["final"]

    if serial_port is None:
        try:
            import serial  # pyserial
        except ImportError:
            raise ui.UserError("talking to the arm needs pyserial, which is not installed", 'pip install "actuatorid[arm]"') from None

        serial_port = serial.Serial(port_name, Feetech.baud, timeout=0.02)
        time.sleep(0.2)
    servos, bus = list(range(1, len(NAMES) + 1)), Feetech()
    saved = {}

    def stop(*_):
        raise KeyboardInterrupt

    previous = interrupts.signal(interrupts.SIGTERM, stop)
    final = None
    try:
        with Arm(serial_port, servos, bus) as arm:
            for s in servos:  # RAM register, back to its old value at the end
                saved[s] = _read_torque_limit(serial_port, s)
                _write_torque_limit(serial_port, s, min(torque_limit, saved[s] or torque_limit))
            reach_room = round(0.05 / TO_RAD)
            arm.go_to(POSES[start], reach_room)
            time.sleep(1.0)
            first = arm.bus.read_positions(arm.port, servos)
            if None in first:
                first = [find(arm.port, s, bus=arm.bus) for s in servos]
            angles0 = np.array([(p - z) * TO_RAD for p, z in zip(first, ZERO)])
            reach = Reach(net, angles0, target)
            ticks = int(round((reach.duration + SETTLE) * RATE))
            silent, seen, began = 0, angles0, time.perf_counter()
            for k in range(ticks + 1):
                now = k / RATE
                command = reach(now, seen)
                goals = [arm.clamp(s, round(z + c / TO_RAD), 10) for s, z, c in zip(servos, ZERO, command)]
                reach.command = np.array([(g - z) * TO_RAD for g, z in zip(goals, ZERO)])
                arm.bus.write_goals(arm.port, servos, goals)
                states = arm.bus.read_states(arm.port, servos)
                if None in states:
                    silent += 1
                    if silent == 10:
                        raise RuntimeError("the arm has stopped answering: unplug the USB cable and plug it in again, and check its power")
                else:
                    silent = 0
                    positions = [st[0] for st in states]
                    seen = np.array([(p - z) * TO_RAD for p, z in zip(positions, ZERO)])
                    for s, p, g, st in zip(servos, positions, goals, states):
                        if abs(p - g) > 250:
                            raise RuntimeError(f"servo {s} is held back at count {p} on the way to {g}, stopping")
                        if st[5] >= TOO_HOT:
                            raise RuntimeError(f"servo {s} is at {st[5]} °C: let the arm cool down, a hot motor also moves differently")
                time.sleep(max(0.0, began + (k + 1) / RATE - time.perf_counter()))
            final = np.abs(seen - target)
    finally:
        try:
            for s, value in saved.items():
                if value is not None:
                    _write_torque_limit(serial_port, s, value)
        finally:
            interrupts.signal(interrupts.SIGTERM, previous)
            serial_port.close()
    return final


def _read_torque_limit(port, servo):
    from .record import read_register

    return read_register(port, servo, TORQUE_LIMIT_REGISTER, 2)


def _write_torque_limit(port, servo, value):
    from .record import write_register

    write_register(port, servo, TORQUE_LIMIT_REGISTER, int(value), 2)


# --- command line -------------------------------------------------------------------------------

def report(target, final, out=print, label="final error", extra=()):
    """Print the final error per joint (rad in, mrad out), whether the reach succeeded, then any `extra` (label, text) pairs."""
    out(ui.fields([(label, f"{1000 * final.max():.1f} mrad worst joint, {1000 * np.sqrt(np.mean(final ** 2)):.1f} RMS"),
                   ("per joint", ", ".join(f"{n} {1000 * e:.1f}" for n, e in zip(NAMES, final))),
                   ("success", f"{'yes' if final.max() < SUCCESS else 'no'} (every joint within {1000 * SUCCESS:.0f} mrad)")] + list(extra)))


@ui.command
def main(argv=None):
    """Command line entry point of `actuatorid policy`: run the pretrained SO-101 reach policy in MuJoCo or on the arm.

    Example:

        actuatorid policy sim --target high
        actuatorid policy run /dev/ttyACM0 --target high          # dry run
        actuatorid policy run /dev/ttyACM0 --target high --go     # moves the arm
    """
    parser = ui.ArgumentParser(description="Run the pretrained SO-101 reach policy: in MuJoCo (sim) or on a real follower arm (run).",
                               epilog="examples:\n  actuatorid policy sim --target high\n  actuatorid policy sim --target 0.3,-0.8,0.9,0.2,0,1 --viewer\n"
                                      "  actuatorid policy run /dev/ttyACM0 --target high\n  actuatorid policy run /dev/ttyACM0 --target high --go")
    where = parser.add_subparsers(dest="where", metavar="{sim,run}", required=True)
    sim = where.add_parser("sim", help="run in MuJoCo and report the error")
    run = where.add_parser("run", help="run on the real arm (dry run unless --go)")
    run.add_argument("port", help="serial port of the follower, e.g. /dev/ttyACM0")
    for p in (sim, run):
        p.add_argument("--target", required=True, help=f"pose ({', '.join(POSES)}) or {len(NAMES)} angles in rad from the model zero, comma-separated")
        p.add_argument("--start", default="mid", choices=list(POSES), help="start pose (default mid)")
        p.add_argument("--weights", default=str(WEIGHTS), help="policy file (default: the one shipped), or none for the reference path alone, a baseline")
    sim.add_argument("--values", default=VALUES, help=f"fitted values for the model, or 'stock' (default {VALUES})")
    sim.add_argument("--model", default="so101", help="MuJoCo model: so101 (downloaded once) or a file")
    sim.add_argument("--viewer", action="store_true", help="watch it in the MuJoCo viewer")
    run.add_argument("--go", action="store_true", help="really move the arm; without it nothing is sent")
    run.add_argument("--torque-limit", type=int, default=TORQUE_LIMIT, help=f"STS3215 Torque_Limit while running, of 1000 (default {TORQUE_LIMIT})")
    args = parser.parse_args(argv)
    target, net = parse_target(args.target), None if args.weights == "none" else MLP.load(args.weights)
    if args.where == "sim":
        from .models import resolve

        model = Sim(resolve(args.model), None if args.values == "stock" else args.values)
        t, q, c, r = model.rollout(net, pose(args.start), target)
        found = metrics(target, t, q, c, r)
        report(target, found["final"], extra=[("tracking", f"{1000 * found['tracking']:.1f} mrad RMS to the reference path over {t[-1]:.1f} s")])
        if args.viewer:
            view(model, q, t)
        return 0
    if not 0 < args.torque_limit <= 1000:
        raise ui.UserError("--torque-limit must be 1 to 1000")
    final = run_arm(args.port, target, args.start, net, go=args.go, torque_limit=args.torque_limit)
    report(target, final, label="final error" if args.go else "simulated final error")
    return 0


def view(sim, angles, t):
    """Replay the reach in the MuJoCo viewer, in real time, then hold the last pose until the window closes."""
    import mujoco
    import mujoco.viewer

    data = mujoco.MjData(sim.model)
    with mujoco.viewer.launch_passive(sim.model, data) as window:
        for k in range(len(t)):
            data.qpos[sim.address] = angles[k]
            mujoco.mj_forward(sim.model, data)
            window.sync()
            time.sleep(1 / RATE)
        while window.is_running():
            window.sync()
            time.sleep(0.05)


if __name__ == "__main__":
    sys.exit(main())
