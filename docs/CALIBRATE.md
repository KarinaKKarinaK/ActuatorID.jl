# Calibrate your arm

Make your simulated SO-100 or SO-101 move like your real one. About ten minutes, two of
them with the arm moving.

## 1. Install

```sh
pip install "actuatorid[arm] @ git+https://github.com/KarinaKKarinaK/ActuatorID.jl#subdirectory=python"
```

The first fit installs Julia, about five minutes once.

## 2. Get ready

- Calibrate the arm with LeRobot first, so that count 2048 is the middle of each joint.
- Plug in the arm's power supply and its USB cable. Close LeRobot and anything else that uses
  the port.
- Find the port: `ls /dev/tty.usbmodem*` on macOS, `ls /dev/ttyACM*` on Linux.
- Clear the space around the arm and take anything out of the gripper. Stay next to it.

## 3. Record and fit

```sh
actuatorid-calibrate --record /dev/ttyACM0 --out my_arm --model so101_new_calib.xml
```

`--model` is the MuJoCo model of the arm ([SO-ARM100 repository](https://github.com/TheRobotStudio/SO-ARM100),
`Simulation/SO101/so101_new_calib.xml`); leave it out if you only need the values.

The arm goes to three poses and makes big steps, random moves and small steps at each, all
joints at once: ten logs, the last one kept out of the fit to test it. It stays inside the
position limits stored in each servo, stops if a joint is held back, and always goes back to where it
started and switches off, also on Ctrl-C. The logs are kept in `my_arm_logs/`.

Already have logs? Pass them instead of `--record`: LeRobot `.parquet` files, or CSVs with
`t`, `command_<joint>` and `angle_<joint>` in radians from the model's zero.

## 4. Read the result

```
| Joint | No model | Fitted | kp | delay, ms |
...
| all joints | 59.0 | 9.6 | | |
```

"No model" is how far the arm is from its commands; "Fitted" is how far the calibrated
simulation is from the arm, on the log kept out. On our two SO-101s the fitted error is 5 to
12 mrad. Much higher than that: check the joint names, and that nothing touched the arm.

## 5. Use it

| File | For |
|---|---|
| `my_arm_model.xml` | MuJoCo: the model with your actuator values and delays. Call `actuatorid.sim.prime(model, data)` after each reset |
| `my_arm_isaaclab.py` | Isaac Lab: one actuator config per joint |
| `my_arm_mjlab.py` | mjlab: one actuator config per joint |
| `my_arm.toml` | the values, for `actuatorid-export` (other physics steps, domain randomization ranges) |

If the fit chose an acceleration limit, pass commands through `actuatorid.FirmwareRamp` in
simulation, as the end of the run says.

## 6. Share your numbers

Every arm is a little different, and other people's results are how we learn where the
model holds. [Post yours](https://github.com/KarinaKKarinaK/ActuatorID.jl/issues/new?template=results.yml):
the table from step 4 is enough.

## When something goes wrong

| Message | What to do |
|---|---|
| `no answer from servo N` | the arm's power supply is off or loose; the USB cable alone does not power the servos |
| `servo N is held back` | something blocks the joint, or it carries a load; free it and run again |
| `missed reads` | another program uses the port, or the cable is loose |
| `several serial ports found` | pass the port of the arm you mean |
