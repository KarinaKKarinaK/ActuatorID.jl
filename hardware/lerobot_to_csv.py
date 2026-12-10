"""Turn one episode of a LeRobot dataset into the CSV logs ActuatorID.jl reads.

A LeRobot episode stores, per frame, the commanded joint positions (`action`) and
the measured ones (`observation.state`). This script writes them as one CSV with
the columns `t`, `command_<joint>` and `angle_<joint>` in radians, which
`load_log_matrix` reads, and optionally one `t,command,angle` file per joint.

    python hardware/lerobot_to_csv.py episode.parquet --out episode.csv
    python hardware/lerobot_to_csv.py data/chunk-000/file-000.parquet --episode 3 --out ep3.csv --per-joint logs/

Units: LeRobot stores degrees when the robot was configured with `use_degrees`,
otherwise a value between -100 and 100 of each joint's calibrated range. The
dataset does not say which, so you have to: `--units degrees` (default) or
`--units normalized --range-deg 180` with the calibrated range of the joints.

The range only sets the size of the angles. The time constant and the delay of a
joint do not depend on it, so a rough range is enough to measure those.

STATUS: tested on `lerobot/svla_so101_pickplace` from the Hugging Face hub (format
v3.0, 30 frames per second, normalized units). At 30 frames per second the lag and
delay of a joint can be measured; acceleration and top speed only roughly.
Needs `pandas` and `pyarrow`.
"""

import argparse
import math
from pathlib import Path

import numpy as np
import pandas as pd

SO101_JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("parquet", help="episode or chunk file of the dataset")
    parser.add_argument("--out", required=True, help="CSV file for all joints")
    parser.add_argument("--episode", type=int, default=None, help="episode index, if the file holds several")
    parser.add_argument("--joints", nargs="+", default=SO101_JOINTS, help="joint names, in the order of the dataset")
    parser.add_argument("--units", choices=["degrees", "normalized"], default="degrees")
    parser.add_argument("--range-deg", type=float, nargs="+", default=None,
                        help="calibrated range of the joints for normalized data: one value, or one per joint")
    parser.add_argument("--per-joint", default=None, help="folder for one CSV per joint")
    args = parser.parse_args()
    if args.units == "normalized" and args.range_deg is None:
        parser.error("--units normalized needs --range-deg")

    frames = pd.read_parquet(args.parquet)
    if args.episode is not None:
        frames = frames[frames["episode_index"] == args.episode]
    elif "episode_index" in frames and frames["episode_index"].nunique() > 1:
        parser.error("the file holds several episodes, choose one with --episode")
    if frames.empty:
        parser.error("no frames found for that episode")
    frames = frames.sort_values("timestamp")

    commands = np.stack(frames["action"].to_numpy()).astype(float)
    angles = np.stack(frames["observation.state"].to_numpy()).astype(float)
    if commands.shape[1] != len(args.joints):
        parser.error(f"the dataset has {commands.shape[1]} joints, --joints names {len(args.joints)}")
    # degrees to radians, or share of the calibrated range to radians: -100 to 100 spans
    # the range of a joint, except for the gripper, which LeRobot stores as 0 to 100
    if args.units == "degrees":
        scale = np.full(len(args.joints), math.pi / 180)
    else:
        ranges = args.range_deg * len(args.joints) if len(args.range_deg) == 1 else args.range_deg
        if len(ranges) != len(args.joints):
            parser.error("--range-deg needs one value or one per joint")
        scale = np.array([math.radians(r) / (100 if joint == "gripper" else 200) for r, joint in zip(ranges, args.joints)])
    commands, angles = commands * scale, angles * scale
    time = frames["timestamp"].to_numpy(dtype=float)
    time = time - time[0]

    header = ["t"] + [f"command_{name}" for name in args.joints] + [f"angle_{name}" for name in args.joints]
    np.savetxt(args.out, np.column_stack([time, commands, angles]), delimiter=",", header=",".join(header),
               comments="", fmt="%.6f")
    if args.per_joint:
        folder = Path(args.per_joint)
        folder.mkdir(parents=True, exist_ok=True)
        for i, name in enumerate(args.joints):
            np.savetxt(folder / f"{name}.csv", np.column_stack([time, commands[:, i], angles[:, i]]),
                       delimiter=",", header="t,command,angle", comments="", fmt="%.6f")
    rate = (len(time) - 1) / time[-1] if time[-1] > 0 else float("nan")
    print(f"wrote {len(time)} frames of {len(args.joints)} joints to {args.out} ({rate:.0f} per second)")


if __name__ == "__main__":
    main()
