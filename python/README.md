# actuatorid

Python interface to [ActuatorID.jl](https://github.com/KarinaKKarinaK/ActuatorID.jl):
fit what a robot servo really does from logged motion.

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
from actuatorid.sim import calibrated_model, DelayedCommands

model, delays = calibrated_model("so101_new_calib.xml")   # the official model with values of a real SO-101
delayed = DelayedCommands(delays, model.opt.timestep)
data.ctrl[:] = delayed(action)                            # every mj_step
```

`calibrated_model(xml, "my_arm.toml")` takes your own fitted values instead, and
`python -m actuatorid.sim so101_new_calib.xml so101_calibrated.xml` writes a calibrated
copy of the model file for tools that load one.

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
