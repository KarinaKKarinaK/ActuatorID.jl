# Limits

Back to the [README](../README.md). The short version is in the README's [Limits](../README.md#limits) section.

- **Not ahead everywhere.** BAM's published values beat ours on the follower's elbow
  (5.0 against 5.6 and 6.3 mrad), and on the leader our lead over `mujoco.sysid` is smaller
  (12.5 and 11.6 against 14.7 and 13.3). That is `mujoco.sysid` without the firmware
  ramp; given the same ramp it is a tie within noise on the follower, 0.1 mrad behind
  ([sysid_ramp.md](../benchmark/results/sysid_ramp.md)). The leader's elbow motor heats up holding the arm,
  and at 57 °C its error roughly doubles.
- **Stiff position control hides the gains.** From a position log of a stiff servo only
  the time constant, the torque or acceleration limit, the delay and the deadband can be
  measured, not gain and damping separately. See [More arms](RESULTS_SIM.md#more-arms).
- **One follower and one leader arm measured directly**, five more through public
  datasets at 20 to 30 frames per second with nominal angles. A real servo also has a voltage-dependent
  torque limit and temperature effects that are not in the model.
- **One gain and one force range per joint do not cover every load.** Values fitted on
  the empty arm are too stiff under a payload, values fitted with a payload are worse
  on step moves of the empty arm, and neither predicts the servo's own drive signal.
  An optional gain that falls with the gravity torque (`kp_load`) helps by about 1 mrad
  on 250 g and on empty step moves, but only when payload logs are in the fit, and it
  still does not match empty-arm values on the empty arm. MuJoCo's position actuator
  cannot hold it, so `actuatorid.sim.LoadDependentGain` has to set the gain every step
  ([results](../hardware/results/so101_load_gain.md)).
- **The Isaac Lab export is not tried inside Isaac Lab here.** It is checked against the
  field names in the Isaac Lab 3.x sources (2.x names the effort limit differently);
  PhysX and MuJoCo also step differently. The mjlab export was built in mjlab 1.6.1 on
  the SO-101 model, whose compiled actuators then carry the fitted values; its delay
  runs in mjlab and was not checked there.
- **MJX ignores the actuator delay.** MuJoCo on the GPU (MJX 3.10) loads a model with
  `delay` and runs it as if there were none, without a warning. For MJX or MuJoCo
  Playground use `calibrated_model(xml, native_delay=False)` and delay the commands in
  the environment, as `DelayedCommands` does. MuJoCo Warp is not checked here.
- **The delay buffer has to be primed after a reset.** MuJoCo 3.5 and newer delay the
  command themselves, but fill the buffer with zeros, so for the length of the delay the
  arm is driven toward zero. `actuatorid.sim.prime` fills it with the current command;
  replayed on the real logs this matches the delay applied by hand to within 0.04 mrad,
  and without it the error is 0.3 mrad higher. MuJoCo rounds the delay up to whole
  timesteps.
- **Backlash, deadband, load-dependent friction and the motion profile are checked on
  synthetic logs only.** MuJoCo has none of them to compare with.
- **Error bars are the noise of one recording, not how the arm varies.** Fits of the same
  arm on other moves or with a payload land 2 to 9 standard errors away (to cover 95% of
  them takes ±9, not ±2), so randomization ranges come from several fits, not from one
  fit's error bars.
- **A multithreaded fit from Python can crash inside Julia** (seen on one dataset, twice).
  Set `PYTHON_JULIACALL_THREADS=1` if it does; the fit is slower but finishes.
- **The acceleration limit is measured on one SO-101.** On six public LeRobot datasets
  (teleoperated, 30 Hz) it never shows, so fit it (`fit_acceleration`, `--acceleration fit`)
  rather than assume it ([table](../hardware/results/presets_acceleration.md)). A policy trained without the ramp fails with it: in MuJoCo the
  best one goes from 2.3 to 59 mrad. Train with it (`learned_policy.py lm ... VALUES^39.0`).
- **A fast sweep at one pose does not carry to another.** On the follower's `high_steps` test logs
  shoulder_lift is off by 17 to 20 mrad, almost all of it in the last 2 s, where the sweep reaches
  2 to 3 Hz at the high pose and the shoulder runs near its torque limit. The train logs sweep only at
  the mid and side poses, so the torque limit and damping are not pinned there. Adding one high-pose
  sweep from the other session brings `high_steps` from 13 to 7 or 8 mrad (shoulder 30 to 14) but costs
  0.05 to 0.2 mrad on random logs, which is why `--record` has no high-pose sweep. A gain that falls with
  gravity torque (`kp_load`) and a different torque limit alone do not fix it
  ([notes](../benchmark/results/firmware.md#caveats)).
- **Whole-arm fits take link masses as known.** Where gravity is too weak to give the
  torque scale, the rotor inertia has to be given, as on the Koch arm.
- **Joint limits are not modelled.** Keep test moves away from them.
- **Coulomb friction needs a slow log.** From fast moves alone it is often 5% off or
  more; its whole effect on the SO-101 is about two encoder counts. Adding a log of
  slow moves brings it within 2% on the whole arm.
- **Error bars cover rounding, not a wrong model.** On thirty simulated joints with the
  encoder's rounding the truth lies within two standard errors in 89% of the values and
  within three in 98% (`validation/error_bars.jl`; 95% and 99.7% would be ideal).
  Against MuJoCo's SO-101 joints only 7 of 20 values are within three: there the
  single-joint model is itself an approximation, which no error bar shows.
- **The learned friction is only valid for speeds the log reached.**
