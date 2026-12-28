"""Sim-to-real test of a learned feedback policy: trained in MuJoCo, run on the real arm.

A small policy reads the joint angles 50 times a second and sets the position commands
so that every joint follows a moving target, a sum of slow and fast waves (0.2 to 1.2 Hz). It is
linear per joint, trained by random search (Mania et al., 2018), once in the official
model and once with each set of fitted values. Following a moving target on a servo with
10 to 40 ms of delay and a soft gain is where timing matters: the policy has to command
ahead of the target by the right amount, and one that learned in a model without the
delay or with the wrong gain leads by the wrong amount on the real arm.

    python hardware/learned_policy.py train so101_new_calib.xml     # writes hardware/policy/learned_*.npz
    python hardware/learned_policy.py sim so101_new_calib.xml       # every policy in every model
    sh hardware/learned_policy.sh                                   # the real arm runs each policy
    python hardware/learned_policy.py score > hardware/results/so101_learned_policy.md
    python hardware/learned_policy.py arms so101_new_calib.xml      # does a policy carry over to other arms?

The delay is MuJoCo's own actuator delay (MuJoCo 3.5 or newer), put in by
`actuatorid.sim.apply_values`. Angles and commands are relative to the mid pose, as the
loggers write them. Needs mujoco and numpy.
"""
import os
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

ROOT = Path(__file__).parent
sys.path.insert(0, str(ROOT.parent / "python"))
from actuatorid.sim import FirmwareRamp, acceleration_limits, apply_values, prime  # noqa: E402

NAMES = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
POSE = np.array([2047, 1400, 2500, 2047, 2047, 2047])
ZERO = np.array([2048, 2048, 2048, 2048, 2048, 1426])
OFFSET = (POSE - ZERO) * 2 * np.pi / 4096
RATE, TIMESTEP, AMPLITUDE, REACH = 50, 0.001, 0.2, 0.3
SCALE = np.array([0.2, 2.0, 0.2, 0.2, 1.0, 1.0])  # typical size of each input: error, speed, last action, angle, target speed, 1
FOLDER = ROOT / "policy"
SETS = {"official": None, "actuatorid": "so101_calibrated", "actuatorid_mixed": "so101_calibrated_mixed",
        "mujoco_sysid_mixed": "so101_sysid_mixed_fitdelay"}  # mujoco.sysid on the same logs, its own delay


def targets(seed, duration):
    """Times and per-joint targets: three waves of 0.2 to 1.2 Hz each, at most AMPLITUDE, from 0."""
    rng = np.random.default_rng(seed)
    t = np.arange(0, duration, 1 / RATE)
    path = np.zeros((len(t), len(NAMES)))
    for j in range(len(NAMES)):
        frequency, phase = rng.uniform(0.2, 1.2, 3), rng.uniform(0, 2 * np.pi, 3)
        wave = np.sum(np.sin(2 * np.pi * frequency * t[:, None] + phase) - np.sin(phase), axis=1)
        path[:, j] = AMPLITUDE * wave / np.max(np.abs(wave)) * np.clip(t / 1.0, 0, 1)  # eased in over the first second
    return t, path


class Policy:
    """Commands from angles, the same code in simulation and on the arm.

    Per joint the command is the target plus `weights . inputs`, the inputs being the
    error to the target, the speed, the last such addition, the angle, the target's speed
    and 1, each scaled to about one. The addition is held within REACH.
    """

    def __init__(self, weights, seed=0, duration=12.0):
        self.weights = np.asarray(weights, dtype=float)
        self.t, self.path = targets(seed, duration)
        self.rate = np.gradient(self.path, 1 / RATE, axis=0)
        self.last_angles, self.last_time, self.last_action = None, None, np.zeros(len(NAMES))

    def target(self, now):
        return self.path[min(int(now * RATE + 1e-9), len(self.path) - 1)]

    def __call__(self, now, angles):
        angles = np.asarray(angles, dtype=float)
        speed = np.zeros(len(NAMES)) if self.last_angles is None else (angles - self.last_angles) / max(now - self.last_time, 1e-3)
        target, rate = self.target(now), self.rate[min(int(now * RATE + 1e-9), len(self.path) - 1)]
        inputs = np.stack([target - angles, speed, self.last_action, angles, rate, np.ones(len(NAMES))], axis=1) / SCALE
        action = np.clip(np.sum(self.weights * inputs, axis=1), -REACH, REACH)
        self.last_angles, self.last_time, self.last_action = angles, now, action
        return np.clip(target + action, -REACH, REACH)


def load_policy(path, seed=0, duration=12.0):
    """A trained policy from its file, for `hardware/log_feetech_arm.py --signal policy:PATH`."""
    weights = np.loadtxt(path, delimiter=",") if str(path).endswith(".csv") else np.load(path)["weights"]
    return Policy(weights, seed, duration)


def build(xml, fitted, payload=0.0, acceleration="fitted"):
    """The official model, with fitted values and delays in place if given, holding `payload` kg,
    the servos' acceleration limit (a ramp) in front of the motors: by default the limits the fit
    found (none if it found none), else `acceleration` in rad/s^2, or no ramp with None.

    A fit with a ramp explains the servo's lag with it and fits little delay, so a policy trained
    on those values without the ramp sees an arm faster than the real one: on the follower it
    tracked at 33.4 mrad instead of 8.5 (results/so101_session_2026-12-15.md)."""
    spec = mujoco.MjSpec.from_file(str(xml))
    if payload:  # as in replay_mujoco.py: a sphere 8 cm out from the wrist, touching nothing
        hand = spec.compile().body(spec.compile().jnt_bodyid[spec.compile().joint("wrist_roll").id]).name
        spec.body(hand).add_body(name="payload", pos=[0.0, 0.0, -0.08]).add_geom(
            type=mujoco.mjtGeom.mjGEOM_SPHERE, size=[0.01, 0, 0], mass=payload, contype=0, conaffinity=0)
    spec.option.timestep = TIMESTEP
    spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    if fitted:
        apply_values(spec, fitted if Path(fitted).suffix else ROOT / "results" / f"{fitted}.toml")
    model = spec.compile()
    if isinstance(acceleration, str):
        path = (fitted if Path(fitted).suffix else ROOT / "results" / f"{fitted}.toml") if fitted else None
        limits = acceleration_limits(path) if path else None
        acceleration = None if limits is None or np.all(np.isinf(limits)) else limits
    return model, [model.jnt_qposadr[model.joint(n).id] for n in NAMES], [model.actuator(n).id for n in NAMES], acceleration


def advance(model, data, motor, ramp, command):
    """One policy tick of physics, the command through the firmware ramp if there is one."""
    steps = round(1 / (RATE * TIMESTEP))
    if ramp is None:
        data.ctrl[motor] = command
        mujoco.mj_step(model, data, nstep=steps)
        return
    for _ in range(steps):
        data.ctrl[motor] = ramp(command)
        mujoco.mj_step(model, data)


def rollout(sim, weights, seed, duration):
    """Run the policy in the model. Returns the angles and targets at every tick."""
    model, address, motor, acceleration = sim
    data = mujoco.MjData(model)
    data.qpos[address] = OFFSET
    data.ctrl[motor] = OFFSET
    mujoco.mj_forward(model, data)
    prime(model, data)
    policy = Policy(weights, seed, duration)
    ramp = None if acceleration is None else FirmwareRamp(acceleration, OFFSET, TIMESTEP)
    angles, wanted, actions = [], [], []
    for k in range(len(policy.t)):
        q = data.qpos[address] - OFFSET
        command = policy(k / RATE, q) + OFFSET
        angles.append(q.copy()); wanted.append(policy.target(k / RATE)); actions.append(policy.last_action)
        advance(model, data, motor, ramp, command)
    return np.array(angles), np.array(wanted), np.array(actions)


def reward(sim, weights, seed, duration=4.0):
    if isinstance(sim, list):  # several arms: each episode on one of them
        sim = sim[seed % len(sim)]
    angles, wanted, actions = rollout(sim, weights, seed, duration)
    return -1000 * (np.mean((angles - wanted) ** 2) + 0.05 * np.mean(np.diff(actions, axis=0) ** 2))


def train(sim, rounds=100, directions=16, best=8, step=0.02, noise=0.03, seed=0, score=None, weights=None, map=map, log=None):
    """Augmented random search, version V1-t: try +/- random changes, keep the best directions.

    `score(sim, weights, episode)` is the reward (default: tracking, `reward`), `weights` the start
    (default: zeros of this file's policy), `map` runs the rollouts (a pool's starmap-style map for
    several cores), `log(round, score)` is called after each check. benchmark/train_reach.py uses it
    for the reach MLP."""
    score = score or reward
    rng = np.random.default_rng(seed)
    weights = np.zeros((len(NAMES), len(SCALE))) if weights is None else np.asarray(weights, dtype=float)
    many = lambda ws, episodes: np.array(list(map(score, [sim] * len(ws), ws, episodes)))
    check = lambda w: np.mean(many([w] * 3, [500 + k for k in range(3)]))  # fixed sequences, none used in training
    best_weights, best_score = weights, check(weights)
    for round_ in range(rounds):
        deltas = rng.standard_normal((directions, *weights.shape))
        episode = 1000 * seed + round_
        both = many([weights + noise * d for d in deltas] + [weights - noise * d for d in deltas], [episode] * (2 * directions))
        plus, minus = both[:directions], both[directions:]
        keep = np.argsort(-np.maximum(plus, minus))[:best]
        spread = np.std(np.concatenate([plus[keep], minus[keep]])) or 1.0
        weights = weights + step / (best * spread) * np.einsum("k,k...->...", plus[keep] - minus[keep], deltas[keep])
        if round_ % 5 == 4 and (checked := check(weights)) > best_score:
            best_weights, best_score = weights, checked
        if log and round_ % 5 == 4:
            log(round_ + 1, best_score)
    return best_weights  # the best seen on the check sequences, so training never ends worse than it began


def fit_lm(sims, weights=None, seeds=range(1, 7), duration=4.0, iterations=30, h=1e-3):
    """Levenberg-Marquardt on the tracking error in MuJoCo itself, the Jacobian by forward
    differences of whole rollouts (MuJoCo is deterministic, and with 36 weights that is 37
    rollouts a step). The delay is MuJoCo's own, so nothing differs from the model the
    policy will be scored in. `sims` is one model or a list, sequences shared out in turn."""
    sims = sims if isinstance(sims, list) else [sims]
    def residual(x):
        parts = []
        for k, seed in enumerate(seeds):
            angles, wanted, actions = rollout(sims[k % len(sims)], x.reshape(len(NAMES), len(SCALE)), seed, duration)
            parts += [(angles - wanted).ravel(), np.sqrt(0.05) * np.diff(actions, axis=0).ravel()]
        return np.concatenate(parts)
    x = np.zeros(len(NAMES) * len(SCALE)) if weights is None else np.asarray(weights, dtype=float).ravel()
    r = residual(x); cost = r @ r; damping = 1e-3
    for _ in range(iterations):
        J = np.column_stack([(residual(x + h * e) - r) / h for e in np.eye(len(x))])
        A, g = J.T @ J, J.T @ r
        while damping < 1e8:
            step = -np.linalg.solve(A + damping * np.diag(np.diag(A) + 1e-12), g)
            trial = residual(x + step)
            if trial @ trial < cost:
                x, r, cost, damping = x + step, trial, trial @ trial, max(damping / 3, 1e-9)
                break
            damping *= 4
        else:
            break  # no downhill step at any damping
    return x.reshape(len(NAMES), len(SCALE))


def tracking(sim, weights, seeds=range(100, 105), duration=12.0):
    """Error to the targets, mrad RMS over the held-out target sequences."""
    errors = [rollout(sim, weights, seed, duration)[:2] for seed in seeds]
    return 1000 * np.sqrt(np.mean(np.concatenate([a - w for a, w in errors]) ** 2))


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else ""
    if mode == "train":
        FOLDER.mkdir(exist_ok=True)
        np.savez(FOLDER / "learned_none.npz", weights=np.zeros((len(NAMES), len(SCALE))))  # command = target
        only = os.environ.get("ONLY")  # ONLY=mujoco_sysid_mixed trains just that one, keeping the others
        for name, fitted in SETS.items():
            if only and name != only:
                continue
            sim = build(sys.argv[2], fitted)
            weights = train(sim)
            np.savez(FOLDER / f"learned_{name}.npz", weights=weights)
            print(f"{name}: {tracking(sim, weights):.1f} mrad in its own model, {tracking(sim, np.zeros_like(weights)):.1f} with no policy")
    elif mode == "sim":
        sims = {name: build(sys.argv[2], fitted) for name, fitted in SETS.items()}
        policies = {"none (command = target)": np.zeros((len(NAMES), len(SCALE)))}
        policies |= {f"trained in {name}": np.load(FOLDER / f"learned_{name}.npz")["weights"] for name in SETS}
        # trained by exact gradients through the Julia arm model (hardware/gradient_policy.jl)
        policies |= {f"gradients in Julia, {f.stem.removeprefix('learned_gradient_')}": np.loadtxt(f, delimiter=",")
                     for f in sorted(FOLDER.glob("learned_gradient_*.csv"))}
        print("Each policy run in each model on five held-out target sequences of 12 s: error to the targets,")
        print("mrad RMS (`hardware/learned_policy.py sim`). The fitted models stand in for the real arm here.\n")
        print("| Policy | " + " | ".join(f"run in {name}" for name in SETS) + " |")
        print("|---|" + "---|" * len(SETS))
        for label, weights in policies.items():
            print(f"| {label} | " + " | ".join(f"{tracking(sim, weights):.1f}" for sim in sims.values()) + " |")
    elif mode == "arms":
        presets = sorted((ROOT.parent / "python" / "actuatorid" / "presets").glob("*.toml"))
        arms = {"this arm (mixed fit)": build(sys.argv[2], "so101_calibrated_mixed")} | {f.stem: build(sys.argv[2], str(f)) for f in presets}
        ours = train(arms["this arm (mixed fit)"])
        print("A policy trained on one arm, and one trained on all the other arms together, run on each arm")
        print("in MuJoCo: error to the targets, mrad RMS, five held-out sequences (`hardware/learned_policy.py arms`).")
        print("The other arms are the presets, fitted on public LeRobot datasets.\n")
        print("| Run on | No policy | Trained on this arm | Trained on the other six arms |")
        print("|---|---|---|---|")
        for name, sim in arms.items():
            others = train([s for n, s in arms.items() if n != name], seed=1)
            cells = [tracking(sim, np.zeros_like(ours)), tracking(sim, ours) if name != "this arm (mixed fit)" else float("nan"), tracking(sim, others)]
            print(f"| {name} | " + " | ".join("own arm" if np.isnan(c) else f"{c:.1f}" for c in cells) + " |")
    elif mode == "lm":
        # python hardware/learned_policy.py lm XML VALUES[@kg][^acceleration][,VALUES...] OUT.csv [START.csv]
        def model_from(spec):
            spec, acceleration = (spec.split("^") + [None])[:2]
            values, mass = (spec.split("@") + ["0"])[:2]
            return build(sys.argv[2], values, float(mass), None if acceleration is None else float(acceleration))
        sims = [model_from(v) for v in sys.argv[3].split(",")]
        start = np.loadtxt(sys.argv[5], delimiter=",") if len(sys.argv) > 5 else None
        began = time.time(); weights = fit_lm(sims, start)
        if start is not None:
            before, after = (np.mean([tracking(s, w) for s in sims]) for w in (start, weights))
            if after >= before:  # e.g. a refit gone wrong: never hand the arm a worse policy
                print(f"the retrained policy is no better ({after:.1f} against {before:.1f} mrad); keeping the one it started from")
                weights = start
        np.savetxt(sys.argv[4], weights, delimiter=",", fmt="%.10g")
        print(f"trained in MuJoCo in {time.time() - began:.0f} s; " + ", ".join(f"{tracking(s, weights):.1f}" for s in sims) + " mrad on held-out sequences")
    elif mode == "log":
        # stands in for the real arm in a refit round (hardware/refit_round.sh): runs a policy
        # in a model and writes what the logger would, angles rounded to whole encoder counts
        #   python hardware/learned_policy.py log XML VALUES[@kg] POLICY OUT_PREFIX [seeds 200,201,202]
        values, mass = (sys.argv[3].split("@") + ["0"])[:2]
        sim = build(sys.argv[2], values, float(mass))
        model, address, motor, acceleration = sim
        for seed in [int(x) for x in (sys.argv[6] if len(sys.argv) > 6 else "200,201,202").split(",")]:
            data = mujoco.MjData(model)
            data.qpos[address] = OFFSET; data.ctrl[motor] = OFFSET
            mujoco.mj_forward(model, data); prime(model, data)
            policy = load_policy(sys.argv[4], seed)
            ramp = None if acceleration is None else FirmwareRamp(acceleration, OFFSET, TIMESTEP)
            count = 2 * np.pi / 4096
            rows = []
            for k in range(len(policy.t)):
                q = np.round((data.qpos[address] - OFFSET) / count) * count
                command = policy(k / RATE, q)
                rows.append(np.concatenate([[k / RATE], command, q]))
                advance(model, data, motor, ramp, command + OFFSET)
            header = "t," + ",".join(f"{kind}_{n}" for kind in ("command", "angle") for n in NAMES)
            np.savetxt(f"{sys.argv[5]}_{seed}.csv", np.array(rows), delimiter=",", header=header, comments="", fmt="%.6f")
    elif mode == "score":
        runs_in = FOLDER.with_name(FOLDER.name + os.environ.get("SUFFIX", ""))  # SUFFIX as in learned_policy.sh
        print("Policies trained in MuJoCo, run on the real arm. Error of the real arm to the targets,")
        print("mrad RMS (`hardware/learned_policy.py score`).\n")
        print("| Policy trained in | " + " | ".join(NAMES) + " | all joints |")
        print("|---|" + "---|" * (len(NAMES) + 1))
        # every policy with runs on the arm: real_learned_<policy>_<seed>.csv
        for name in sorted({f.stem.removeprefix("real_learned_").rsplit("_", 1)[0] for f in runs_in.glob("real_learned_*.csv")}):
            runs = sorted(f for f in runs_in.glob(f"real_learned_{name}_*.csv") if f.stem.rsplit("_", 1)[1].isdigit()
                          and f.stem.rsplit("_", 1)[0] == f"real_learned_{name}")  # not another policy whose name starts the same
            if not runs:
                continue
            errors = []
            for run in runs:
                log = np.genfromtxt(run, delimiter=",", names=True)
                angles = np.column_stack([log[f"angle_{n}"] for n in NAMES])
                policy = Policy(np.zeros((len(NAMES), len(SCALE))), seed=int(run.stem.split("_")[-1]))
                errors.append(1000 * (angles - np.array([policy.target(now) for now in log["t"]])))
            e = np.concatenate(errors)
            cells = " | ".join(f"{np.sqrt(np.mean(e[:, j] ** 2)):.1f}" for j in range(len(NAMES)))
            print(f"| {name} ({len(runs)} runs) | {cells} | {np.sqrt(np.mean(e ** 2)):.1f} |")
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
