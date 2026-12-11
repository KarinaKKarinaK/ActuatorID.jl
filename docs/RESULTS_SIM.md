# Results in simulation

Back to the [README](../README.md). Results on a real arm are in [RESULTS_REAL.md](RESULTS_REAL.md).

Ground truth is a robot model running in MuJoCo. A script moves the joints and records
what a logger on the real arm would see: time, commanded angle, and measured angle
rounded to the 4096 counts per turn of the real encoder. The fit never sees MuJoCo's values.

## Whole arm: SO-101

The official model by [TheRobotStudio](https://github.com/TheRobotStudio/SO-ARM100). All
six joints move at once and are fitted together with the arm's rigid body dynamics.
Link masses are taken as known, so gravity gives the torque scale and the results are
in newton metres. Two logs at 500 Hz are fitted together: 10 seconds of fast moves and
16 seconds of slow ones. Difference from the true value:

| Joint | Position gain | Damping | Torque limit | Coulomb friction | Friction, fast log only |
|---|---|---|---|---|---|
| shoulder_pan | +0.4% | -0.5% | -0.6% | +1.9% | +4.9% |
| shoulder_lift | +0.1% | -0.4% | -0.3% | -0.2% | +1.7% |
| elbow_flex | +0.0% | -0.7% | -0.3% | -0.0% | +3.3% |
| wrist_flex | +0.1% | -1.0% | -1.1% | +1.4% | +7.3% |
| wrist_roll | +0.3% | -0.6% | -0.6% | -1.3% | -4.3% |
| gripper | -0.1% | -1.0% | -0.6% | -0.5% | +5.5% |

Rotor inertia, one value for all joints: -0.3% from the true 0.028 kg m².
**Round trip:** with the fitted values written back into MuJoCo, replaying the commands
lands within 0.5 to 0.8 mrad RMS of the original log; the encoder's rounding alone
leaves 0.44 mrad.

**Time.** The starting guess from single-joint fits takes 42 s. The whole-arm fit then
takes 15 s for the fast log and 31 s for both. The previous release needed 245 s for
the fast log alone. The difference is a fixed-step integrator that treats velocity
terms implicitly (`solver = :semi_implicit`): one simulation of the arm takes 12 ms
instead of 234 ms. The mass matrix now comes from the composite rigid body algorithm,
0.25 us instead of 1.33 us.

## Head-to-head with `mujoco.sysid`

MuJoCo's own identification tool on the same fast log, from the same starting guess,
fitting the same 25 values (`benchmark/mujoco_sysid.py`, MuJoCo 3.10):

| | ActuatorID.jl | `mujoco.sysid` |
|---|---|---|
| Fit time | 15 s | 45 s |
| Position gain | within 0.4% | within 1.0% |
| Damping | within 1.2% | within 2.7% |
| Torque limit | within 1.1% | within 0.3% |
| Coulomb friction | 1.7 to 7.3% off | 0.5 to 3.1% off on five joints, -96% on one |
| Rotor inertia | -0.2% | -0.2% |

The comparison favours `mujoco.sysid`: the log was made by MuJoCo with the same time
step, so its model can reproduce the data exactly, while ActuatorID.jl uses its own
dynamics and a smoothed friction model.

## Head-to-head with BAM

[BAM](https://github.com/Rhoban/bam) fits logs from a pendulum test rig, so the rig was
built in MuJoCo: one joint with the SO-101's motor values swinging 0.5 kg on a 0.2 m
arm, logged at 200 Hz with the 4096 count encoder. Both tools fit the same three logs
(BAM's own trajectories) and then predict two logs neither has seen
(`benchmark/bam_logs.py`, `benchmark/bam_compare.jl`, BAM commit `a3d02da`).

Fit times on one core of an Apple M5 (`julia -t 1`; BAM runs one worker by default),
compilation excluded:

| | Fit time | Prediction error, `half_sine` | Prediction error, `sin_sin` |
|---|---|---|---|
| ActuatorID.jl, `solver = :stick_slip`, told mass and length | 4.5 s | 0.44 mrad RMS | 0.49 mrad RMS |
| ActuatorID.jl, one joint, gravity fitted | 8 s | 0.65 mrad RMS | 0.71 mrad RMS |
| BAM, model m1, 300 trials | 6 s | 7.6 mrad RMS | 20.0 mrad RMS |
| BAM, model m1, 1000 trials | 20 s | 3.3 mrad RMS | 2.6 mrad RMS |
| BAM, model m1, 3000 trials | 58 s | 0.47 mrad RMS | 0.50 mrad RMS |
| BAM, model m1, 100000 trials | about an hour | 0.47 mrad RMS | 0.50 mrad RMS |
| BAM, model m6, 3000 trials | 135 s | 40.6 mrad RMS | 89.0 mrad RMS |
| BAM, model m6, 20000 trials | 818 s | 0.51 mrad RMS | 0.51 mrad RMS |
| BAM, model m6, 100000 trials | about an hour | 0.53 mrad RMS | 0.51 mrad RMS |

Told the mass and length of the pendulum, as BAM is, and fitted as a one-link arm with
`solver = :stick_slip`, ActuatorID.jl predicts both unseen logs as well as BAM's best,
0.01 to 0.03 mrad apart and on the 0.44 mrad floor that the encoder's rounding sets.
It is 13 times faster on one core and needs no trial budget: BAM needs about 3000
trials and is far off at 1000. The values: gain -0.02%, damping -0.02%, torque limit
+0.03%, rotor inertia +0.4%, friction +0.9%.

**Read this as a tie that favours ActuatorID.jl.** The pendulum is simulated in MuJoCo,
and `:stick_slip` steps the way MuJoCo does (held commands, static friction, the same
1 ms step), while BAM's models describe a real servo. On the real SO-101, where no tool
has that advantage, `:stick_slip` is no better than the default solver. Without it, and
fitting gravity instead of being told it, ActuatorID.jl is 0.2 mrad behind BAM.

How the solver was chosen: it lowers the error on the training logs from 0.79 to 0.47
mrad, so the training logs alone pick it. Before that, a smoother friction curve was
tried and scored on the two validation logs; it was not kept.

The step matters more than the optimizer. With smooth friction and commands that ramp
over a fifth of a sample, the same fit leaves 0.65 and 0.71 mrad; with static friction
and each command held through the whole step, as MuJoCo and the real servo do, the
error drops to the floor. On the real SO-101 the two solvers are within 0.3 mrad of
each other, so the real-arm results keep `:semi_implicit`.

The trajectories and log rate are BAM's own. BAM scores are from BAM's own
simulator (`benchmark/bam_logs.py score`); the saved fits are in `benchmark/bam_data/fits`.

## Whole arm: Koch

A second arm with different links and motors, the Koch low-cost arm from
[MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie). Its model has
heavy rotors and light links, so gravity is too weak to give the torque scale; the
rotor inertia is given as known instead.

| | All six joints |
|---|---|
| Position gain | within 0.8% |
| Velocity gain | within 0.5% |
| Torque limit, on the three joints that reach it | within 0.2% |
| Coulomb friction | 0.4 to 5.0% high (13 to 36% from the fast log alone) |
| Error left | 0.5 to 0.7 mrad |
| Fit time, two logs | 21 s after a 50 s starting guess |

## More arms

The rigid body dynamics are checked against MuJoCo on eleven arms: besides the two
above, the SO-100, Franka Panda and FR3, UR5e, KUKA iiwa 14, xArm7, Lite6, Kinova Gen3
and Unitree Z1, all from MuJoCo Menagerie. Mass matrix and bias forces agree to a
relative 1e-8 on 40 random states of each.

With the semi-implicit integrator a whole-arm fit of any of them takes 30 to 90
seconds. What the fits recover differs:

- **SO-100**, with a slow log added: position gain within 3.3%, velocity gain within
  0.6%, Coulomb friction within 7.1%, torque limit within 5.2%, rotor inertia within 4.9%.
- **Franka Panda and FR3, UR5e, iiwa 14, Lite6, xArm7:** the time constant with which a
  joint follows its command, (kv + damping) / kp, comes out within 1.4 to 5.0%. Gain
  and damping on their own are not recovered, and the fit mostly says so by reporting
  them as not determined. This is a property of stiff position control, not of these
  arms: the joint follows its target like a first order lag, and a position log then
  holds the ratio but not the two values. The real SO-101 servo behaves the same way.
- **Not solved:** the Kinova Gen3 (time constant 20% off), one joint of the xArm7 that
  is replayed 19 mrad off, and the Unitree Z1, where even the true values do not
  replay the log in this model. The Z1 has strong joint friction on very light links;
  a finer step does not help, so the cause is in the friction model, not the solver.

The full table is in [validation/results/zoo.md](../validation/results/zoo.md).

## One joint at a time

A single-joint fit needs no arm description and gives values relative to the inertia
the joint moves. SO-101 at 500 Hz, difference from the true value:

| Joint | Gain | Damping | Torque limit | Coulomb friction | Error left |
|---|---|---|---|---|---|
| shoulder_pan | -1.4% | -1.9% | -1.8% | +1.1% | 0.67 mrad |
| shoulder_lift | -2.2% | -0.4% | -1.5% | +2.0% | 2.56 mrad |
| elbow_flex | -3.1% | -0.4% | -2.2% | -9.0% | 2.67 mrad |
| wrist_flex | -1.2% | -1.1% | -1.3% | -7.6% | 0.69 mrad |
| wrist_roll | -1.1% | -1.5% | -1.4% | -4.3% | 0.48 mrad |

At 100 Hz gain, damping and torque limit stay within 4%. The encoder step of 1.5 mrad
alone leaves 0.44 mrad of rounding noise. These use the 17.8 N m/rad gain of the
model's `joints_properties.xml`. With its stock gain of 998 N m/rad the motor is at its
limit almost all the time: torque limit and damping are still recovered within 1.2%,
but the gain itself is hard to see through the encoder (12 to 15% high on four joints,
not determined on the fifth).

## Learned friction

Real gearboxes resist most just as they start to move, which a viscous and a Coulomb
term cannot describe. `fit_friction` puts a small neural network of joint speed inside
the equation of motion and fits it together with the physical values:

| | Physical model | With learned friction |
|---|---|---|
| Error left (noise added: 1.0 mrad) | 3.58 mrad | 0.99 mrad |
| Friction curve against the true one | off by up to 30% | within 8% at every speed tested |
| A second log it was not fitted on | more than twice the error | at the noise level |

## A designed test move

How well a log pins down the parameters depends on the motion in it. `design_signal`
searches for the most informative move of the same size and length. On a soft joint
the worst-known parameter goes from ±3.7% to ±0.7%.

## Speed

The same model and fit written three times, on one 8 second log at 100 Hz:

| | ActuatorID.jl | JAX and Diffrax | NumPy and SciPy |
|---|---|---|---|
| One simulation | 0.42 ms | 0.47 ms | 41.2 ms |
| One gradient (6 values) | 1.90 ms, exact | 0.75 ms, exact | 300.6 ms, finite differences |
| Fit from one starting point | 34 ms | 51 ms | 18.2 s |
| Error left (noise added: 2.0 mrad) | 2.01 mrad | 2.02 mrad | 5.48 mrad |

Apple M5, Julia 1.13.4, Python 3.14.2, JAX 0.12.1, Diffrax 0.7.2, SciPy 1.18.1; compile
time excluded. Scripts are in `benchmark/`. JAX is faster on a single gradient. The fit
is faster here because it is solved as a least squares problem: Levenberg-Marquardt
needs 27 simulations where the JAX version, driven by SciPy's L-BFGS, needs 33
gradients. A least squares solver in JAX would narrow that gap. SciPy alone has no
derivative of a solved differential equation, so it is slow and stops early.
