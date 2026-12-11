# actuatorid

Python interface to [ActuatorID.jl](https://github.com/KarinaKKarinaK/ActuatorID.jl):
fit what a robot servo really does from logged motion.

```sh
pip install actuatorid
```

The first import installs Julia and the package if they are missing, which takes a few minutes once.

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

## Using the fitted delay

MuJoCo has no actuator delay, so the fitted delay has to be applied to the commands:

```python
delayed = actuatorid.DelayedCommands([j["values"]["delay"] for j in result["joints"]], model.opt.timestep)
data.ctrl[:] = delayed(action)   # once per simulation step
```

## From a LeRobot dataset

```
pip install "actuatorid[lerobot]"
actuatorid-lerobot file-000.parquet --units normalized --range-deg 200 --out so101_actuators
```

Fits all episodes in the file but the last, predicts the last, prints the error per
joint and writes `so101_actuators.xml` for the MuJoCo model. The arm is an SO-100 or
SO-101 unless `--arm` and `--start` say otherwise.
