# SO-101 reach policy, evaluated in simulation

Output of `python benchmark/train_reach.py eval`. 100 held-out reaches (seed 12345): start and target
drawn in the training box, mid pose +/- 0.8, 0.5, 0.5, 0.6, 0.8, 0.4 rad per joint; each reach runs
for its minimum-jerk time (peak 0.8 rad/s) plus 1 s. Success: every joint ends within
10 mrad of the target (mean of the last 0.2 s). Fitted values: library:sts3215-follower with its
firmware ramp and delay; held-out random values: a new draw from the training ranges per reach.
These are simulations; the real arm is not in this table.

| Policy | Run in | Success | Final error, worst joint, median (mrad) | 90th percentile | RMS to reference (mrad) |
|---|---|---|---|---|---|
| reference only (no policy) | fitted values | 5% | 15.5 | 18.2 | 21.6 |
| reference only (no policy) | fitted, held-out random values | 2% | 15.4 | 18.5 | 25.3 |
| reference only (no policy) | stock model | 100% | 0.4 | 0.4 | 3.7 |
| trained on fitted values + randomization | fitted values | 88% | 6.5 | 10.4 | 13.3 |
| trained on fitted values + randomization | fitted, held-out random values | 83% | 6.7 | 11.5 | 15.5 |
| trained on fitted values + randomization | stock model | 4% | 21.5 | 32.1 | 50.9 |
| trained on the stock model | fitted values | 5% | 15.5 | 18.2 | 21.6 |
| trained on the stock model | fitted, held-out random values | 2% | 15.4 | 18.5 | 25.3 |
| trained on the stock model | stock model | 100% | 0.4 | 0.4 | 3.7 |

Sim-to-real-gap proxy: the row "trained on the stock model" run in "fitted values" is a policy
trained without ActuatorID, run on an arm that behaves like the fitted follower.

The stock model (kp 998, no ramp, no delay) follows the reference to 0.4 mrad, so random search found
nothing to add there and kept its start, zero output: the stock-trained policy is the reference alone, and
its rows match those of no policy. On the fitted follower that leaves about 15 mrad of sag at the end of
every reach (mostly elbow_flex, kp about 26). The fitted-trained policy learns to command past the target
by that much, which is also why it overshoots in the stiff stock model. Training: 300 rounds of 24
directions, 4 reaches per episode, seed 0; 25.5 min wall time for both policies on 3 laptop cores.
