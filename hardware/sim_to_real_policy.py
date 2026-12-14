"""Sim-to-real test of a controller designed in MuJoCo: does it work on the real arm?

For each set of values, MuJoCo designs the commands that make the simulated arm follow
a reference path of fast reaching moves (iterative learning control, run in simulation
only). The real arm then plays each command file, and the score is how closely it
follows the reference. A model that is wrong about lag, delay or overshoot designs
commands that miss on the real arm. "Plain" sends the reference itself, no model.

    python hardware/sim_to_real_policy.py design so101_new_calib.xml        # writes hardware/policy/*.csv
    sh hardware/sim_to_real_policy.sh                                       # the real arm plays each file
    python hardware/sim_to_real_policy.py score > hardware/results/so101_policy.md

Commands and angles are relative to the mid pose, as the loggers write them. Needs mujoco and numpy.
"""
import os
import sys
import tomllib
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from replay_mujoco import NAMES, ZERO, load_model, replay as replay_with  # noqa: E402

POSE = np.array([2047, 1400, 2500, 2047, 2047, 2047])
OFFSET = (POSE - np.array([ZERO[n] for n in NAMES])) * 2 * np.pi / 4096
RATE, DURATION, AMPLITUDE = 100.0, 12.0, 0.2
SLOW = float(os.environ.get("SLOW") or 1)  # SLOW=2: the same targets, each move and hold twice as long
FOLDER = Path(__file__).parent / "policy"
SETS = {
    "plain": None,
    "official": "",
    "mujoco_sysid": "so101_sysid",
    "mujoco_sysid_delays": "so101_sysid_delay",
    "actuatorid": "so101_calibrated",
    "actuatorid_mixed": "so101_calibrated_mixed",
    "actuatorid_ramp": "so101_calibrated_mixed_ramp",
    "actuatorid_2logs_ramp": "so101_calibrated_2logs_ramp",  # the two logs of "actuatorid", the limit chosen by the fit
    "actuatorid_6logs": "so101_calibrated_6logs_ramp",  # six logs over three poses (hardware/more_logs.jl)
    "mujoco_sysid_6logs": "so101_sysid_fitdelay_6logs",  # mujoco.sysid on the same six logs
    "tool_6logs": "so101_tool_6logs",  # the same six logs, as the tool fits them now (hardware/tool_fits.jl)
    "tool_record": "so101_tool_record",  # the logs of --record, as the tool fits them now
    "bam": "",  # BAM's published servo values, designed by hardware/compare_bam.py
    "mujoco_sysid_record": "so101_sysid_record_small",  # mujoco.sysid on the logs of "record_small"
    "record_small": "so101_record_small",  # a later --record, whose plan also has small moves
    "one_command": "so101_one_command",  # what `actuatorid-calibrate --record` wrote, as it came out
}
if os.environ.get("ARM") == "leader":  # the SO-101 leader arm: its own fits, its own folder
    suffix = os.environ.get("SUFFIX", "")  # e.g. _3logs: the fits on three logs
    FOLDER = FOLDER / f"leader{suffix}{'_slow' if SLOW != 1 else ''}"
    SETS = {"plain": None, "official": "", "mujoco_sysid": f"so101leader_sysid_fitdelay{suffix}", "actuatorid": f"so101leader_calibrated{suffix}",
            "actuatorid_6logs": "so101leader_calibrated_6logs", "mujoco_sysid_6logs": "so101leader_sysid_fitdelay_6logs",
            "tool": "so101leader_tool_2nd_day", "mujoco_sysid_2nd_day": "so101leader_sysid_fitdelay_2nd_day",
            # both on the same ten logs of that day, six with big moves and four with small ones
            "tool_10logs": "so101leader_tool_10logs", "mujoco_sysid_10logs": "so101leader_sysid_fitdelay_10logs",
            "mujoco_sysid_record": "so101leader_sysid_record_small",  # mujoco.sysid on the logs of "record_small"
            "record_small": "so101leader_record_small"}  # what --record wrote, with small moves in its plan
elif os.environ.get("SUFFIX"):  # e.g. _v2: a new round on the follower in its own folder
    FOLDER = FOLDER.with_name(FOLDER.name + os.environ["SUFFIX"])
ACCELERATION = 254 * 100 * 2 * np.pi / 4096  # the servos' acceleration limit, about 39 rad/s^2


def reference():
    """Minimum-jerk moves to a new random target every 0.8 to 1.6 s, each joint on its own, at most AMPLITUDE."""
    rng = np.random.default_rng(int(os.environ.get("PATH_SEED") or 7))  # PATH_SEED=8: another path
    t = np.arange(0, DURATION, 1 / RATE)
    path = np.zeros((len(t), len(NAMES)))
    for j in range(len(NAMES)):
        value, now = 0.0, 1.0
        while now < DURATION - 1.5:
            target, length = rng.uniform(-AMPLITUDE, AMPLITUDE), rng.uniform(0.25, 0.5)
            hold = rng.uniform(0.8, 1.6)
            length, hold = length * SLOW, hold * SLOW
            s = np.clip((t - now) / length, 0, 1)
            blend = 10 * s**3 - 15 * s**4 + 6 * s**5
            path[:, j] = np.where(t >= now, value + (target - value) * blend, path[:, j])
            value, now = target, now + hold
    return t, path


def design(xml, fitted, t, path, rounds=40):
    """Commands that make this model follow `path`: each round adds the error, shifted earlier by the joint's lag."""
    model, delay = load_model(xml, fitted)
    ramp = ACCELERATION if fitted and "_ramp" in str(fitted) else None
    if fitted:  # actuatorid-calibrate writes the limit it chose next to the values
        with open(fitted, "rb") as file:
            own = {j["name"]: j["acceleration"] for j in tomllib.load(file)["joint"] if "acceleration" in j}
        ramp = np.array([own.get(n, np.inf) for n in NAMES]) if own else ramp
    replay = lambda *a: replay_with(*a, ramp)
    # each joint's lag in this model: the shift that best lines its response up with the path
    response = replay(model, delay, t, path + OFFSET, OFFSET) - OFFSET
    lead = [1 + min(range(30), key=lambda k: np.mean((response[k:, j] - path[:len(t) - k, j]) ** 2)) for j in range(len(NAMES))]
    # per joint: keep the best commands so far, halve the step when a round makes a joint worse,
    # so the design never ends worse than sending the path itself (it diverged on the leader's
    # sagging elbow before)
    commands, gain = path.copy(), np.full(len(NAMES), 0.5)
    error = path - (replay(model, delay, t, commands + OFFSET, OFFSET) - OFFSET)
    best, best_score = commands.copy(), np.sqrt(np.mean(error**2, axis=0))
    for _ in range(rounds):
        trial = best.copy()
        for j in range(len(NAMES)):
            trial[:-lead[j] or None, j] += gain[j] * error[lead[j]:, j]
        trial = np.clip(trial, -AMPLITUDE - 0.1, AMPLITUDE + 0.1)
        trial_error = path - (replay(model, delay, t, trial + OFFSET, OFFSET) - OFFSET)
        score = np.sqrt(np.mean(trial_error**2, axis=0))
        better = score < best_score
        best[:, better], best_score[better] = trial[:, better], score[better]
        error[:, better] = trial_error[:, better]
        gain[~better] /= 2
    simulated = replay(model, delay, t, best + OFFSET, OFFSET) - OFFSET
    return best, 1000 * np.sqrt(np.mean((simulated - path) ** 2))


def write(path, t, columns):
    header = "t," + ",".join(f"command_{n}" for n in NAMES)
    np.savetxt(path, np.column_stack([t, columns]), delimiter=",", header=header, comments="", fmt="%.6f")


def main():
    mode = sys.argv[1] if len(sys.argv) > 1 else ""
    t, path = reference()
    if mode == "design":
        FOLDER.mkdir(exist_ok=True)
        write(FOLDER / "reference.csv", t, path)
        for name, fitted in SETS.items():
            if os.environ.get("SETS") and name not in os.environ["SETS"].split():  # SETS="plain official" designs only those
                continue
            if fitted is None:
                commands, inside = path, float("nan")
            else:
                commands, inside = design(sys.argv[2], f"hardware/results/{fitted}.toml" if fitted else None, t, path)
            write(FOLDER / f"commands_{name}.csv", t, commands)
            print(f"{name}: follows the reference in its own model to {inside:.1f} mrad RMS")
    elif mode == "score":
        print("Commands designed in MuJoCo with each set of values, played on the real arm. Error of the")
        print("real arm against the reference path, mrad RMS (`hardware/sim_to_real_policy.py`).\n")
        print("| Commands designed with | " + " | ".join(NAMES) + " | all joints |")
        print("|---|" + "---|" * (len(NAMES) + 1))
        for name in SETS:
            runs = sorted(f for f in FOLDER.glob(f"real_{name}_*.csv") if f.stem == f"real_{name}_{f.stem.rsplit('_', 1)[1]}"
                          and f.stem.rsplit("_", 1)[1].isdigit())  # not another set whose name starts the same
            if not runs:
                continue
            errors = []
            for run in runs:
                log = np.genfromtxt(run, delimiter=",", names=True)
                angles = np.column_stack([log[f"angle_{n}"] for n in NAMES])
                wanted = np.column_stack([np.interp(log["t"], t, path[:, j]) for j in range(len(NAMES))])
                errors.append(1000 * (angles - wanted))
            e = np.concatenate(errors)
            cells = " | ".join(f"{np.sqrt(np.mean(e[:, j] ** 2)):.1f}" for j in range(len(NAMES)))
            print(f"| {name} ({len(runs)} runs) | {cells} | {np.sqrt(np.mean(e ** 2)):.1f} |")
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
