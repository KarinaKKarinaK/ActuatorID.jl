"""Make pendulum test rig logs in MuJoCo for a comparison with Rhoban BAM, and score BAM on them.

BAM (github.com/Rhoban/bam) fits servo models from logs of a pendulum test rig: a
servo that swings a known mass on a known arm. This script builds that rig in MuJoCo
with motor values close to the stock SO-101 servo, plays BAM's own powered test
trajectories on it and writes every log twice from the same simulation: as BAM's raw
JSON and as the CSV (t, command, angle) that ActuatorID.jl reads. Some trajectories
are kept aside as validation logs that neither tool fits on.

BAM is not installed. Pass the path of a clone of its repository with --bam. Run with
a python that has `mujoco`, `numpy` and BAM's fit dependencies (`colorama`, `optuna`,
`cmaes`), for example a virtual environment:

    python3 -m venv bamenv
    bamenv/bin/pip install numpy colorama optuna cmaes mujoco

Steps, with BAM cloned to ./bam and the data written to benchmark/bam_data:

    # 1. record the logs
    bamenv/bin/python benchmark/bam_logs.py record --bam bam --out benchmark/bam_data

    # 2. BAM's own processing step (resamples to a fixed time step) and fit.
    #    --model is m1 (simplest) to m6 (richest). --trials defaults to 100000, which
    #    takes about an hour per model on these logs; m1 stops improving before 3000.
    cd bam
    for part in train validation; do
        ../bamenv/bin/python -m bam.process --raw ../benchmark/bam_data/bam_raw/$part \
            --logdir ../benchmark/bam_data/bam/$part --dt 0.005
    done
    ../bamenv/bin/python -m bam.fit --actuator sts3215 --model m1 --trials 3000 \
        --logdir ../benchmark/bam_data/bam/train --output ../benchmark/bam_data/bam_m1.json
    cd ..

    # 3. score the fitted BAM model on the validation logs with BAM's simulator
    bamenv/bin/python benchmark/bam_logs.py score --bam bam \
        --params benchmark/bam_data/bam_m1.json --logdir benchmark/bam_data/bam/validation

    # 4. the same logs with ActuatorID.jl
    julia --project benchmark/bam_compare.jl benchmark/bam_data

The trajectory `lift_and_drop` of BAM switches the motor off and lets the arm fall.
ActuatorID.jl has no such mode, so only powered trajectories are used, for both tools.
"""

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

# the rig: a point mass on a light arm, hanging straight down at angle zero
MASS = 0.5  # kg
LENGTH = 0.2  # m, gravity torque is 0.98 N m when the arm is level
GRAVITY = 9.80665  # m/s^2, the value BAM's pendulum model uses

# the motor, close to the stock SO-101 servo with the soft gain of validation/data/soft_500hz
KP = 17.8  # N m/rad
TORQUE_LIMIT = 3.35  # N m
ARMATURE = 0.028  # kg m^2
DAMPING = 0.6  # N m s/rad
FRICTIONLOSS = 0.052  # N m

# what the BAM log says about the servo. BAM's kp is the gain register of the firmware,
# not N m/rad. 32 is its default for the STS3215; with BAM's shipped values for that
# servo it is about 18.7 N m/rad, and BAM fits a correction (error_gain_ratio) on top.
BAM_KP = 32
BAM_VIN = 7.4  # V
BAM_ACTUATOR = "sts3215"

TIMESTEP = 0.001  # physics step, s
RATE = 200.0  # log rate, Hz: the 5 ms step that BAM's documentation processes logs to
ENCODER_STEP = 2 * np.pi / 4096  # the STS3215 reports 4096 counts per turn

TRAIN = ["sin_time_square", "up_and_down", "steps"]
VALIDATION = ["sin_sin", "half_sine"]

RIG = f"""
<mujoco model="pendulum_rig">
  <option timestep="{TIMESTEP}" gravity="0 0 -{GRAVITY}"/>
  <worldbody>
    <body name="arm">
      <joint name="servo" type="hinge" axis="0 1 0" damping="{DAMPING}"
             frictionloss="{FRICTIONLOSS}" armature="{ARMATURE}"/>
      <inertial pos="0 0 -{LENGTH}" mass="{MASS}" diaginertia="1e-8 1e-8 1e-8"/>
    </body>
  </worldbody>
  <actuator>
    <position name="servo" joint="servo" kp="{KP}" forcerange="-{TORQUE_LIMIT} {TORQUE_LIMIT}"/>
  </actuator>
</mujoco>
"""


def record_one(trajectory) -> list[tuple[float, float, float, float]]:
    """Play one trajectory on the rig. Returns rows of time, command, encoder angle and speed."""
    import mujoco

    model = mujoco.MjModel.from_xml_string(RIG)
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)  # angle zero with command zero is already at rest
    steps_per_sample = round(1 / (RATE * TIMESTEP))
    rows = []
    for sample in range(int(trajectory.duration * RATE) + 1):
        time = sample / RATE
        command, powered = trajectory(time)
        if not powered:
            raise ValueError("only powered trajectories are supported")
        angle = round(data.qpos[0] / ENCODER_STEP) * ENCODER_STEP
        rows.append((time, float(command), angle, float(data.qvel[0])))
        data.ctrl[0] = command  # held until the next sample, like a bus servo command
        for _ in range(steps_per_sample):
            mujoco.mj_step(model, data)
    return rows


def truth() -> dict[str, float]:
    """The values behind the logs, also divided by the inertia as ActuatorID.jl reports them."""
    inertia = MASS * LENGTH**2 + ARMATURE
    return {
        "mass": MASS,
        "length": LENGTH,
        "inertia": inertia,
        "kp": KP,
        "torque_limit": TORQUE_LIMIT,
        "armature": ARMATURE,
        "damping": DAMPING,
        "frictionloss": FRICTIONLOSS,
        "k": KP / inertia,
        "b": DAMPING / inertia,
        "c": FRICTIONLOSS / inertia,
        "limit": TORQUE_LIMIT / inertia,
        "gravity_sin": -MASS * GRAVITY * LENGTH / inertia,
    }


def record(out: Path) -> None:
    from bam.trajectory import trajectories

    for part, names in (("train", TRAIN), ("validation", VALIDATION)):
        for folder in ("bam_raw", "bam", "csv"):
            (out / folder / part).mkdir(parents=True, exist_ok=True)
        for name in names:
            rows = record_one(trajectories[name])
            # BAM's raw log, as its recorders write it (bam/feetech/record.py). BAM needs
            # the speed field but only reads its first sample, to start its simulation.
            log = {
                "mass": MASS,
                "arm_mass": 0.0,
                "length": LENGTH,
                "kp": BAM_KP,
                "vin": BAM_VIN,
                "motor": BAM_ACTUATOR,
                "trajectory": name,
                "entries": [
                    {"timestamp": t, "position": a, "speed": v, "goal_position": u,
                     "torque_enable": True}
                    for t, u, a, v in rows
                ],
            }
            with open(out / "bam_raw" / part / f"{name}.json", "w") as file:
                json.dump(log, file)
            with open(out / "csv" / part / f"{name}.csv", "w", newline="") as file:
                writer = csv.writer(file)
                writer.writerow(["t", "command", "angle"])
                writer.writerows((f"{t:.4f}", f"{u:.6f}", f"{a:.6f}") for t, u, a, _ in rows)
            print(f"{part:10s} {name:16s} {len(rows)} samples")
    with open(out / "truth.json", "w") as file:
        json.dump(truth(), file, indent=2)
    print(f"wrote logs at {RATE:g} Hz to {out}")


def score(params: str, logdir: str) -> None:
    """Replay each log with BAM's simulator and the fitted parameters, as bam.fit scores a log."""
    from bam.logs import Logs
    from bam.model import load_model
    from bam.simulate import Simulator

    for log in sorted(Logs(logdir).logs, key=lambda log: log["filename"]):
        simulator = Simulator(load_model(params))
        positions, _, _ = simulator.rollout_log(log, simulate_control=True)
        measured = np.array([entry["position"] for entry in log["entries"]])
        error = np.array(positions, dtype=float) - measured
        name = Path(log["filename"]).stem
        print(f"{name:16s} MAE {1e3 * np.mean(np.abs(error)):7.3f} mrad   "
              f"RMS {1e3 * np.sqrt(np.mean(error**2)):7.3f} mrad   {len(error)} samples")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    commands = parser.add_subparsers(dest="action", required=True)
    for name in ("record", "score"):
        command = commands.add_parser(name)
        command.add_argument("--bam", required=True, help="path of a clone of the BAM repository")
        if name == "record":
            command.add_argument("--out", required=True, help="folder for the logs")
        else:
            command.add_argument("--params", required=True, help="parameter file written by bam.fit")
            command.add_argument("--logdir", required=True, help="folder of processed BAM logs")
    args = parser.parse_args()
    sys.path.insert(0, args.bam)
    if args.action == "record":
        record(Path(args.out))
    else:
        score(args.params, args.logdir)


if __name__ == "__main__":
    main()
