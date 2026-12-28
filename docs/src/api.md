# Julia API

Every exported function and type of ActuatorID.jl. Angles are in radians and times in
seconds. A single-joint fit ([`fit`](@ref)) gives values divided by the joint inertia; an
arm fit ([`fit_arm`](@ref)) gives physical units.

```@index
Pages = ["api.md"]
```

## Single joint

```@docs
ServoParams
simulate
test_signal
synthetic_log
fit
FitResult
time_constant
information
design_signal
drift
```

## Logs and reports

```@docs
load_log
save_log
report
explore
explore_live
```

## Learned friction

```@docs
FrictionNet
LearnedFit
fit_friction
friction
```

## Whole arm

```@docs
Arm
Link
load_arm
with_payload
inverse_dynamics
bias_forces
mass_matrix
gravity_amplitude
JointServo
load_log_matrix
firmware_ramp
simulate_arm
fit_arm
ArmFitResult
first_guess
fit_acceleration
fit_payload
compensate
```

## Firmware model (opt-in)

```@docs
FirmwareRegisters
FirmwareServo
simulate_firmware
fit_firmware
FirmwareFitResult
save_firmware
load_firmware
load_registers
```

## Export

```@docs
mujoco_xml
urdf_xml
save_servos
load_servos
```
