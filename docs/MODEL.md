# The model

Back to the [README](../README.md).

## Why

A simulator moves like the textbook motor. A real joint has friction, a torque limit,
a delay and play in its gears, so a controller or policy that works in simulation
misbehaves on the arm. The official SO-101 model, for example, has no delay where the
real servos react about 10 to 35 ms late, and a gain that makes it overshoot where the real
joint settles smoothly. ActuatorID.jl measures those values from the arm itself:

- **Sim-to-real.** Calibrate the simulator before training, so a policy meets the same lag and limits it will have on the robot.
- **Fault finding.** Compare today's fit with last month's and see which joint changed (`drift`).
- **Build checks.** Six servos of one type should give the same numbers.
- **Controller tuning.** Choose gains on a model that behaves like your hardware.

**Who it is for:** people training policies or controllers in simulation for low-cost
arms (SO-100, SO-101, Koch) who need them to work on the real arm; researchers who
need measured actuator values with error bars; builders who want to check their servos.

## The joint model

One joint, position controlled, as in a bus servo:

```
motor        = clamp(k * dead(target - measured) - kv * speed, -limit, limit)
acceleration = motor - b * speed - (c + load_friction * |motor|) * sign(speed) - learned(speed)
               + gravity_sin * sin(angle) + gravity_cos * cos(angle)
```

| Value | Meaning |
|---|---|
| `k`, `kv` | position and velocity gain of the motor controller |
| `limit` | the motor's torque limit |
| `b`, `c` | viscous and Coulomb friction |
| `load_friction` | extra friction per unit of motor torque, as in a loaded gearbox |
| `delay` | time from a command to the motor acting on it |
| `gravity_sin`, `gravity_cos` | gravity load on the joint |
| `deadband` | position error the controller ignores |
| `backlash` | play in the gears: the output shaft follows only once it is taken up |
| `profile_acceleration`, `profile_speed` | the motion profile some servos apply to a new target |
| `learned` | optional neural network for friction beyond the terms above |

For a whole arm the same motor drives every joint and rigid body dynamics couple them
(recursive Newton-Euler for the bias forces, composite rigid body for the mass matrix). Those dynamics match MuJoCo's mass matrix to 1e-9 and its
bias forces to 1e-8 on 40 random states of the SO-101, and to the same relative
precision on ten other arms, among them the Franka Panda and FR3, UR5e, KUKA iiwa 14,
xArm7 and Kinova Gen3.

**How it is fitted.** The equation is solved with a Runge-Kutta method, or for a whole
arm optionally with fixed semi-implicit steps as physics engines take them, and
[ForwardDiff.jl](https://github.com/JuliaDiff/ForwardDiff.jl) carries derivatives through
the solver, so the sensitivity of every sample to every value is exact. A
Levenberg-Marquardt optimizer uses those sensitivities from five starting points, in
parallel when Julia has several threads. Error bars come from the same sensitivities
and from how long the residual stays correlated;
a value the log cannot pin down, such as a torque limit the motor never reached, is
reported as `Inf`.

<p align="center"><img src="report.png" width="560" alt="Report of a fit: table of fitted parameters with standard errors, measured and modelled joint angle, and the residual"></p>
