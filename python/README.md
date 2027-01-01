# actuatorid

Python interface to [ActuatorID.jl](https://github.com/KarinaKKarinaK/ActuatorID.jl):
fit what a robot servo really does from logged motion.

<p align="center"><img src="https://raw.githubusercontent.com/KarinaKKarinaK/ActuatorID.jl/main/docs/so101_three_arms.gif" width="860" alt="Animated MuJoCo replay of one run of a real SO-101: the real arm, the stock MuJoCo model and the calibrated model move side by side. The stock model's gripper is off by up to 51 mm, the calibrated one by 8 mm."></p>

One real run, kept out of every fit, replayed in MuJoCo: the real arm, the stock model (gold) and the calibrated model (green).

```sh
pip install actuatorid
```

Using fitted values needs only Python. Fitting runs in Julia, which is installed on the
first fit if it is missing: about five minutes once, then a few seconds to start.

## Measured SO-101 values in MuJoCo, no Julia

```sh
pip install "actuatorid[mujoco]"
```

```python
import mujoco
from actuatorid.sim import calibrated_model, prime

model, _ = calibrated_model("so101_new_calib.xml")   # the official model with values of a real SO-101
data = mujoco.MjData(model)
data.ctrl[:] = first_command                         # e.g. the start pose
prime(model, data)                                   # after every reset: fill the delay buffers with it
```

The command delay goes in as MuJoCo's actuator `delay` (MuJoCo 3.5 and newer), sized for
the model's timestep, so change the timestep in the file, not after loading. On older
MuJoCo, `calibrated_model` returns the delays and `DelayedCommands(delays, model.opt.timestep)`
applies them: `data.ctrl[:] = delayed(action)` every step. MJX (MuJoCo on the GPU) ignores the
actuator delay without a warning: for it, pass `native_delay=False` and delay the commands yourself.

`calibrated_model(xml, "my_arm.toml")` takes your own fitted values instead, and
`python -m actuatorid.sim so101_new_calib.xml so101_calibrated.xml` writes a calibrated
copy of the model file for tools that load one.

## Isaac Lab and domain randomization, no Julia

```sh
actuatorid-export isaaclab my_arm.toml --dt 0.005 > my_arm_actuators.py      # Isaac Lab DelayedPDActuatorCfg per joint
actuatorid-export isaaclab my_arm.toml --kind delayed_implicit                # PD in the solver, as MuJoCo does it
actuatorid-export isaaclab my_arm.toml --kind bam --vin 7.4                   # Isaac Lab's BAM servo (Newton, MJWarp)
actuatorid-export mjlab my_arm.toml --dt 0.005 > my_arm_mjlab.py              # mjlab BuiltinPositionActuatorCfg per joint
actuatorid-export ranges fit_a.toml fit_b.toml fit_c.toml --margin 0.1 --out ranges.toml
```

```python
from actuatorid.export import load_ranges, sample, set_values
from actuatorid.sim import prime

delays = set_values(model, sample(load_ranges(), rng))    # at each reset, on a compiled MjModel
prime(model, data)
```

`set_values` puts the drawn delay into MuJoCo's actuator delay when the model's buffer is
long enough, so compile the model from `apply_values` with values at the top of the delay
range. Any delay that does not fit comes back for `DelayedCommands`.

`load_ranges()` without a file gives the span of three fits of a real SO-101: step
moves, teleoperation and a 250 g payload. The Isaac Lab field names are those of Isaac
Lab 3.x (2.x names the effort limit differently and has no friction torque). Each export is checked against the field
names in the Isaac Lab and mjlab sources, and the BAM motor against the fitted torque law; the export is checked to be valid Python but not run inside Isaac Lab here.

## Checking an arm later

`actuatorid-lerobot new.parquet --units normalized --range-deg 200 --out x --check my_arm.toml`
replays new episodes with saved values and flags joints whose error grew more than
1.5 times (`--tolerance`). It exits with 1 when one did, so it can run in a script.

## Fitting

```python
import actuatorid

log = actuatorid.load_log("wrist_roll.csv")              # columns t, command, angle (s, rad, rad)
result = actuatorid.fit(log, stiff=True, hold=True)      # stiff=True for Feetech and Dynamixel servos
print(result["time_constant"], "s")
print(result["params"]["delay"], "s")

predicted = actuatorid.simulate(result, log["t"], log["command"], angle0=log["angle"][0])
```

`fit` also takes a list of logs of the same joint, and `gravity=True` for a joint that
carries a load.

A whole arm, in physical units, with the lines to paste into a MuJoCo model:

```python
result = actuatorid.fit_arm("arm.toml", [log], start)    # see help(actuatorid.fit_arm)
print(result["mujoco_xml"])
```

Reports, the explorers and learned friction are in the Julia package.


## From a LeRobot dataset

```
pip install "actuatorid[lerobot]"
actuatorid-lerobot file-000.parquet --units normalized --range-deg 200 --out so101_actuators
```

Fits all episodes in the file but the last, predicts the last, prints the error per
joint and writes `so101_actuators.xml` for the MuJoCo model. Add `--model
so101_new_calib.xml` to also get a calibrated copy of the model file. The arm is an SO-100 or
SO-101 unless `--arm` and `--start` say otherwise.
