"""From episodes of a LeRobot dataset to actuator values for a MuJoCo model, in one command.

    pip install "actuatorid[lerobot]"
    actuatorid-lerobot file-000.parquet --units normalized --range-deg 200 --out so101_actuators

A LeRobot episode stores what the arm was told (`action`) and where it was
(`observation.state`). All episodes but the last are fitted, the last one is predicted,
and the error on it is printed next to that of a simulator without an actuator model.
Writes `<out>.xml`, the joint and actuator lines to paste into the MuJoCo model, and
`<out>.toml` with the same values. With `--model so101_new_calib.xml` it also writes a
calibrated copy of that model file, ready to load.

The arm is an SO-100 or SO-101 unless `--arm` names another description (as
`validation/mujoco_arm.py` of ActuatorID.jl writes it) and `--start` its starting values.

Units: LeRobot stores degrees when the robot was configured with `use_degrees`,
otherwise -100 to 100 over each joint's calibrated range (`--units normalized
--range-deg`, one value or one per joint). Zero is taken as the model's zero angle.
At 30 frames per second the lag and the delay are measured well, the rest roughly, and
a gripper that closes on objects is not something an actuator model predicts.
"""

import argparse
import math
import tomllib
from pathlib import Path

import numpy as np

HERE = Path(__file__).parent


def episodes(parquet, units="degrees", range_deg=None, chosen=None):
    """Logs for `fit_arm` from one parquet file: a dict with t, commands and angles in radians per episode."""
    import pandas as pd

    frames = pd.read_parquet(parquet)
    index = frames["episode_index"] if "episode_index" in frames else pd.Series(0, index=frames.index)
    logs = []
    for episode in sorted(index.unique()) if chosen is None else chosen:
        part = frames[index == episode].sort_values("timestamp")
        if part.empty:
            raise ValueError(f"no frames for episode {episode}")
        commands = np.stack(part["action"].to_numpy()).astype(float)
        angles = np.stack(part["observation.state"].to_numpy()).astype(float)
        joints = commands.shape[1]
        if units == "degrees":
            scale = np.full(joints, math.pi / 180)
        else:
            ranges = list(range_deg) * joints if len(range_deg) == 1 else list(range_deg)
            if len(ranges) != joints:
                raise ValueError("range_deg needs one value or one per joint")
            # -100 to 100 spans the range of a joint; the last joint, the gripper, is stored as 0 to 100
            scale = np.array([math.radians(r) / (100 if i == joints - 1 else 200) for i, r in enumerate(ranges)])
        time = part["timestamp"].to_numpy(dtype=float)
        logs.append({"t": time - time[0], "commands": commands * scale, "angles": angles * scale})
    return logs


def main():
    parser = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    parser.add_argument("parquet", help="episode or chunk file of the dataset")
    parser.add_argument("--out", required=True, help="path of the .xml and .toml to write, without the ending")
    parser.add_argument("--episodes", type=int, nargs="+", default=None, help="episodes to use (default: all in the file); the last one is the test")
    parser.add_argument("--units", choices=["degrees", "normalized"], default="degrees")
    parser.add_argument("--range-deg", type=float, nargs="+", default=None, help="calibrated range of the joints, for normalized data")
    parser.add_argument("--arm", default=HERE / "so101.toml", help="description of the links (default: SO-101)")
    parser.add_argument("--start", default=HERE / "so101_start.toml", help="starting values (default: fitted on a real SO-101)")
    parser.add_argument("--model", default=None, help="MuJoCo model file of the arm: also write a calibrated copy of it, in its folder so the meshes are found")
    args = parser.parse_args()
    if args.units == "normalized" and args.range_deg is None:
        parser.error("--units normalized needs --range-deg")

    import actuatorid  # starts Julia, so only after the arguments are checked

    logs = episodes(args.parquet, args.units, args.range_deg, args.episodes)
    if len(logs) < 2:
        parser.error("need at least two episodes: one to fit, one to test")
    with open(args.start, "rb") as file:
        start = [{k: v for k, v in joint.items() if k != "name"} for joint in tomllib.load(file)["joint"]]
    result = actuatorid.fit_arm(args.arm, logs[:-1], start, window=10.0, iterations=40)

    test = logs[-1]
    model = actuatorid.simulate_arm(args.arm, result["joints"], test["t"], test["commands"], test["angles"][0])
    rms = lambda values: 1000 * float(np.sqrt(np.mean(values**2)))
    print(f"fitted {len(logs) - 1} episodes; error on the episode kept out, mrad RMS")
    print("| Joint | No model | Fitted | kp | delay, ms |")
    print("|---|---|---|---|---|")
    for i, joint in enumerate(result["joints"]):
        print(f"| {joint['name']} | {rms(test['commands'][:, i] - test['angles'][:, i]):.1f} | {rms(model[:, i] - test['angles'][:, i]):.1f} | "
              f"{joint['values']['kp']:.1f} | {1000 * joint['values']['delay']:.0f} |")
    Path(f"{args.out}.xml").write_text(result["mujoco_xml"])
    from .sim import save_values

    save_values(result["joints"], f"{args.out}.toml")
    print(f"wrote {args.out}.xml and {args.out}.toml")
    if args.model:
        from .sim import write_calibrated

        copy = Path(args.model).with_name(Path(args.out).name + "_model.xml")
        delays = write_calibrated(args.model, copy, f"{args.out}.toml")
        print(f"wrote {copy}; MuJoCo has no delay, so hold each command back by (s): {[round(d, 4) for d in delays]}")
        print("in Python: actuatorid.DelayedCommands(delays, model.opt.timestep)")


if __name__ == "__main__":
    main()
