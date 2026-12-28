"""Train and evaluate the SO-101 reach policy shipped in python/actuatorid/policies/so101_reach.npz.

    nice -n 15 python benchmark/train_reach.py train      # both policies, 3 processes
    nice -n 15 python benchmark/train_reach.py eval > benchmark/results/reach_policy.md

The policy is `actuatorid.policy.MLP` inside `actuatorid.policy.Reach`: a minimum-jerk reference plus
a bounded correction. It is trained by the random search of hardware/learned_policy.py (`train`,
ARS V1-t) on the parameters of the MLP, starting from zero output (command = reference):

- fitted: the SO-101 model with library:sts3215-follower (firmware ramp, delay), and new values for
  every episode, drawn from the shipped SO-101 ranges (python/actuatorid/so101_ranges.toml) scaled to
  the follower values: each value times the low/middle and high/middle of its range. Those ranges come
  from a fit without the ramp, which puts the servo's lag into 15 to 37 ms of delay; with the ramp the
  follower fit has 0 to 7 ms, so delay is drawn from 0 to 20 ms instead, and the ramp from 30 to 50
  rad/s^2 (fitted: 40). Observations get 1 mrad of noise on top of whole encoder counts.
- stock: the model as downloaded (kp 998, no ramp, no delay), no randomization. Kept in
  benchmark/results/reach_policy_stock.npz, only for the sim-to-real-gap row of the evaluation.

Seeds are fixed (training 0, evaluation 12345); held-out reaches are never used in training.
Needs mujoco and numpy; downloads the SO-101 model once (actuatorid.models).
"""
import functools
import sys
import time
from multiprocessing import Pool
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT / "python"), str(ROOT / "hardware")]
from actuatorid import policy as P  # noqa: E402
from actuatorid.export import load_ranges  # noqa: E402
from actuatorid.models import resolve  # noqa: E402
from actuatorid.sim import load_values  # noqa: E402
from learned_policy import train  # noqa: E402

STOCK_WEIGHTS = ROOT / "benchmark" / "results" / "reach_policy_stock.npz"
REACHES, ROUNDS, DIRECTIONS, BEST, STEP, NOISE = 4, 300, 24, 12, 0.02, 0.02
DELAY, RAMP, SEEN = (0.0, 0.02), (30.0, 50.0), 0.001
_sims = {}


@functools.cache
def ranges():
    """Randomization ranges around the follower values (see the module docstring)."""
    nominal, shipped = load_values(P.VALUES), load_ranges()
    out = {}
    for name, joint in nominal.items():
        out[name] = {}
        for key, (lo, hi) in shipped[name].items():
            middle = (lo + hi) / 2
            out[name][key] = (joint[key] * lo / middle, joint[key] * hi / middle) if middle > 0 else (joint[key], joint[key])
        out[name]["delay"] = DELAY
    return out


def sim(kind):
    if kind not in _sims:
        _sims[kind] = P.Sim(resolve("so101"), None if kind == "stock" else P.VALUES, max_delay=DELAY[1])
    return _sims[kind]


def randomize(kind, rng):
    """Put new values in place for a fitted sim; the stock sim stays as it is."""
    model = sim(kind)
    if kind == "fitted":
        spread = ranges()
        model.set({n: {k: float(rng.uniform(lo, hi)) for k, (lo, hi) in j.items()} for n, j in spread.items()}, rng.uniform(*RAMP))
    return model


def score(kind, params, episode):
    """Reward of one episode: REACHES reaches, each with its own draw of values and of start and target."""
    rng = np.random.default_rng(episode)
    net, total = P.MLP(P.SIZES, params), 0.0
    for start, target in P.draw(rng, REACHES):
        model = randomize(kind, rng)
        t, q, c, r = model.rollout(net, start, target, noise=SEEN if kind == "fitted" else 0.0, rng=rng)
        settle = t >= t[-1] - P.SETTLE
        total -= 1000 * (np.mean((q - r) ** 2) + 2 * np.mean((q[settle] - target) ** 2) + 0.05 * np.mean(np.diff(c - r, axis=0) ** 2))
    return total / REACHES


def trained(kind, pool):
    began = time.time()
    log = lambda k, s: print(f"  {kind}: round {k}/{ROUNDS}, best check score {s:.3f}, {time.time() - began:.0f} s", flush=True)
    start = P.MLP(P.SIZES, seed=0).params
    return train(kind, ROUNDS, DIRECTIONS, BEST, STEP, NOISE, seed=0, score=score, weights=start, map=lambda f, *a: pool.starmap(f, zip(*a)), log=log)


def evaluate(net, kind, n=100, seed=12345):
    """Final error and success on `n` held-out reaches; in "fitted_random" each reach gets its own held-out draw of values."""
    rng = np.random.default_rng(seed)
    rows = []
    for start, target in P.draw(rng, n):
        if kind == "fitted_random":
            model = randomize("fitted", rng)
        else:
            model = sim(kind)
            if kind == "fitted":
                model.set(model.values)
        rows.append(P.metrics(target, *model.rollout(net, start, target, noise=SEEN if kind != "stock" else 0.0, rng=rng)))
    return rows


def _evaluate(args):
    name, params, kind = args
    return name, kind, evaluate(None if params is None else P.MLP(P.SIZES, params), kind)


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else ""
    with Pool(3) as pool:
        if mode == "train":
            for kind, path in (("fitted", P.WEIGHTS), ("stock", STOCK_WEIGHTS)):
                params = trained(kind, pool)
                path.parent.mkdir(parents=True, exist_ok=True)
                P.MLP(P.SIZES, params).save(path, trained_on=kind, seed=0, rounds=ROUNDS)
                print(f"{kind}: wrote {path.relative_to(ROOT)} ({path.stat().st_size} bytes)", flush=True)
        elif mode == "eval":
            policies = {"reference only (no policy)": None, "trained on fitted values + randomization": P.MLP.load().params,
                        "trained on the stock model": P.MLP.load(STOCK_WEIGHTS).params}
            kinds = {"fitted": "fitted values", "fitted_random": "fitted, held-out random values", "stock": "stock model"}
            jobs = [(name, params, kind) for name, params in policies.items() for kind in kinds]
            results = {(name, kind): rows for name, kind, rows in pool.map(_evaluate, jobs)}
            print("# SO-101 reach policy, evaluated in simulation\n")
            print("Output of `python benchmark/train_reach.py eval`. 100 held-out reaches (seed 12345): start and target")
            print(f"drawn in the training box, mid pose +/- {', '.join(f'{b:g}' for b in P.BOX)} rad per joint; each reach runs")
            print(f"for its minimum-jerk time (peak {P.SPEED:g} rad/s) plus {P.SETTLE:g} s. Success: every joint ends within")
            print(f"{1000 * P.SUCCESS:.0f} mrad of the target (mean of the last 0.2 s). Fitted values: {P.VALUES} with its")
            print("firmware ramp and delay; held-out random values: a new draw from the training ranges per reach.")
            print("These are simulations; the real arm is not in this table.\n")
            print("| Policy | Run in | Success | Final error, worst joint, median (mrad) | 90th percentile | RMS to reference (mrad) |")
            print("|---|---|---|---|---|---|")
            for name in policies:
                for kind, label in kinds.items():
                    rows = results[(name, kind)]
                    worst = np.array([r["max_final"] for r in rows]) * 1000
                    print(f"| {name} | {label} | {np.mean([r['success'] for r in rows]):.0%} | {np.median(worst):.1f} | "
                          f"{np.percentile(worst, 90):.1f} | {1000 * np.mean([r['tracking'] for r in rows]):.1f} |")
            print("\nSim-to-real-gap proxy: the row \"trained on the stock model\" run in \"fitted values\" is a policy")
            print("trained without ActuatorID, run on an arm that behaves like the fitted follower.")
            print("\nThe stock model (kp 998, no ramp, no delay) follows the reference to 0.4 mrad, so random search found")
            print("nothing to add there and kept its start, zero output: the stock-trained policy is the reference alone, and")
            print("its rows match those of no policy. On the fitted follower that leaves about 15 mrad of sag at the end of")
            print("every reach (mostly elbow_flex, kp about 26). The fitted-trained policy learns to command past the target")
            print("by that much, which is also why it overshoots in the stiff stock model. Training: 300 rounds of 24")
            print("directions, 4 reaches per episode, seed 0; 25.5 min wall time for both policies on 3 laptop cores.")
        else:
            print(__doc__)
            return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
