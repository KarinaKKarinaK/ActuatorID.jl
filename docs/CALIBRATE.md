# Calibrate your arm

Make your simulated SO-100 or SO-101 move like your real one. About ten minutes, two of
them with the arm moving.

## 1. Install

```sh
pip install "actuatorid[arm]"
```

The first fit installs Julia, about one to two minutes once.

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
Error on the log kept out (<the last log>.csv), fitted on 9 log(s)
  joint         no model  fitted  community       kp  delay
                    mrad    mrad       mrad  N m/rad     ms
  ------------  --------  ------  ---------  -------  -----
  shoulder_pan      ...
  ------------  --------  ------  ---------  -------  -----
  all joints        59.0     9.6        ...

Summary
  held-out error  9.6 mrad RMS (no model 59.0, community ...)
  wrote           my_arm_model.xml (calibrated model, delays included)
                  my_arm.toml (values)
                  ...
  next            actuatorid-passport <the same logs> --out my_arm   (a page to keep or share)
```

Progress (starting Julia, the fit and its time) goes to stderr, the results to stdout, so
`actuatorid-calibrate ... > result.txt` keeps only the table and the summary; `--quiet` drops the progress.

"no model" is how far the arm is from its commands; "fitted" is how far the calibrated
simulation is from the arm, on the log kept out; "community" is the same for the values of 52 public
SO-100/SO-101 datasets (`library:sts3215-community`), unfitted. On our two SO-101s the fitted error is 5 to
12 mrad. Much higher than that: check the joint names, and that nothing touched the arm.

## 5. Use it

| File | For |
|---|---|
| `my_arm_model.xml` | MuJoCo: the model with your actuator values and delays. Call `actuatorid.sim.prime(model, data)` after each reset |
| `my_arm_isaaclab.py` | Isaac Lab: one actuator config per joint |
| `my_arm_mjlab.py` | mjlab: one actuator config per joint |
| `my_arm_genesis.py` | Genesis: per-joint setters, plus a command filter for the delay and the firmware ramp |
| `my_arm.toml` | the values, for `actuatorid-export` (other physics steps, domain randomization ranges) |

If the fit chose an acceleration limit, pass commands through `actuatorid.FirmwareRamp` in
simulation, as the end of the run says.

## 6. Share your numbers

Every arm is a little different, and other people's results are how we learn where the
model holds. [Post yours](https://github.com/KarinaKKarinaK/ActuatorID.jl/issues/new?template=results.yml):
the table from step 4 is enough.

## Dynamixel (untested on hardware)

A Koch v1.1 follower (Dynamixel X-series servos) records the same way. This has not been run
on a real arm yet: keep a hand on the power switch the first time.

```sh
actuatorid-calibrate --record /dev/ttyUSB0 --servos dynamixel --out my_arm --model low_cost_robot_arm.xml
```

- Calibrate the arm with LeRobot first: it sets the operating modes, puts the middle of each
  joint at count 2047 and stores the ranges the recorder stays inside.
- The links and joint names are those of the Koch model in MuJoCo Menagerie
  (`low_cost_robot_arm`); there is no official Koch v1.1 MuJoCo model.
- The poses, the zero and the joint directions are not yet checked on a real Koch. If the
  fitted error is far above the SO-101's, check that a positive angle in the logs turns each
  joint the same way as in the model.
- `my_arm_logs/servos.csv` keeps each servo's operating mode and firmware profile.
  Details: [HARDWARE.md](HARDWARE.md#dynamixel-untested-on-hardware).

## When something goes wrong

| Message | What to do |
|---|---|
| `no answer from servo N` | the arm's power supply is off or loose; the USB cable alone does not power the servos |
| `servo N is held back` | something blocks the joint, or it carries a load; free it and run again |
| `missed reads` | another program uses the port, or the cable is loose |
| `not a position mode` (Dynamixel) | set the arm up with LeRobot first |
| `hardware error` (Dynamixel) | the servo hit overload, overheating or a supply problem: power cycle it and find the cause |
| `several serial ports found` | pass the port of the arm you mean |
