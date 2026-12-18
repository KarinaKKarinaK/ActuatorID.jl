"""Is the difference between two sets of values bigger than the scatter between logs?

    python hardware/paired_compare.py so101_new_calib.xml > hardware/results/so101_paired.md

Replays every held-out log with every set of values (hardware/replay_mujoco.py), then
compares two sets log by log: the mean difference, a 95% interval for it from 10000
bootstrap resamples of the logs, and on how many logs each set is closer to the real arm.
Logs: the 42 whole-arm logs of the second day and teleoperation runs 2 to 6; the mixed fits were trained on two of them (mid_small, mid_big), see second_day_summary.py for the 40 logs in no fit.
"""
import glob
import subprocess
import sys

import numpy as np

POSES = {"mid": "2047,1400,2500,2047,2047,2047", "high": "2047,1700,2200,2047,2047,2047",
         "side": "2500,1400,2500,2300,2047,2047"}
SETS = {
    "ActuatorID.jl, step logs": "so101_calibrated",
    "ActuatorID.jl, mixed": "so101_calibrated_mixed",
    "mujoco.sysid, step logs": "so101_sysid",
    "mujoco.sysid, mixed": "so101_sysid_mixed",
    "mujoco.sysid given our delays, step logs": "so101_sysid_delay",
    "mujoco.sysid given our delays, mixed": "so101_sysid_mixed_delay",
}
PAIRS = [  # ours first
    ("ActuatorID.jl, step logs", "mujoco.sysid, step logs"),
    ("ActuatorID.jl, step logs", "mujoco.sysid given our delays, step logs"),
    ("ActuatorID.jl, mixed", "mujoco.sysid, mixed"),
    ("ActuatorID.jl, mixed", "mujoco.sysid given our delays, mixed"),
    ("ActuatorID.jl, mixed", "mujoco.sysid given our delays, step logs"),
]


def errors(xml, fitted, pose, logs):
    """All-joint error of every log, mrad RMS, in the order given."""
    out = subprocess.run([sys.executable, "hardware/replay_mujoco.py", xml, "--fitted", f"hardware/results/{fitted}.toml",
                          "--pose", pose, *logs], capture_output=True, text=True, check=True).stdout
    return [float(line.split("|")[-2]) for line in out.splitlines()[2:]]


def main():
    xml = sys.argv[1]
    groups = {
        "Step moves, 42 logs of the second day": [(POSES[p], sorted(glob.glob(f"hardware/logs_arm/so101_{p}_*.csv")) +
                                                  sorted(glob.glob(f"hardware/logs_arm2/so101_{p}_*.csv"))) for p in POSES],
        "Teleoperation, runs 2 to 6": [(POSES["mid"], [f"hardware/logs_teleop/so101_teleop{i}.csv" for i in range(2, 7)])],
    }
    rng = np.random.default_rng(0)
    print("Paired comparison on logs in no fit, all joints, mrad RMS (`hardware/paired_compare.py`).")
    print("Difference is the other set minus ours: above zero means ours is closer to the real arm.\n")
    for title, parts in groups.items():
        table = {name: np.concatenate([errors(xml, f, pose, logs) for pose, logs in parts]) for name, f in SETS.items()}
        n = len(next(iter(table.values())))
        print(f"### {title}\n")
        print("| Ours | Other | Ours, mean | Other, mean | Difference | 95% interval | Logs where ours is closer |")
        print("|---|---|---|---|---|---|---|")
        for ours, other in PAIRS:
            d = table[other] - table[ours]
            boot = [rng.choice(d, n).mean() for _ in range(10000)]
            low, high = np.percentile(boot, [2.5, 97.5])
            print(f"| {ours} | {other} | {table[ours].mean():.1f} | {table[other].mean():.1f} | {d.mean():+.2f} | "
                  f"{low:+.2f} to {high:+.2f} | {int((d > 0).sum())} of {n} |")
        print()


if __name__ == "__main__":
    main()
