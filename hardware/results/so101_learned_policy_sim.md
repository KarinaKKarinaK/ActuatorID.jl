Each policy run in each model on five held-out target sequences of 12 s: error to the targets,
mrad RMS (`hardware/learned_policy.py sim`). The fitted models stand in for the real arm here.

| Policy | run in official | run in actuatorid | run in actuatorid_mixed |
|---|---|---|---|
| none (command = target) | 5.5 | 31.2 | 32.3 |
| trained in official | 5.5 | 31.2 | 32.3 |
| trained in actuatorid | 64.6 | 6.3 | 6.9 |
| trained in actuatorid_mixed | 50.3 | 5.8 | 5.5 |
| gradients in Julia, so101_calibrated_mixed | 16.7 | 2.1 | 2.3 |
| gradients in Julia, other_six_arms | 21.5 | 22.5 | 34.8 |

The official model follows the moving targets to 5.5 mrad with no policy at all, so
training there finds nothing to change: the best policy it finds is to send the target
(training keeps the best weights seen on three check sequences, and none beat that). Both
fitted models say the same policy is 31 to 32 mrad off on the real servo, because it
never commands ahead of the target to make up for the delay and the soft gain. A policy
trained in one fitted model works in the other (5.8 and 6.9 mrad); one trained in a
fitted model leads too much for the official model (50 to 65 mrad).

These are predictions. `sh hardware/learned_policy.sh` runs the same policies, the same
code, on the real arm, and `hardware/learned_policy.py score` writes
`so101_learned_policy.md`.

**Exact gradients instead of random search.** `hardware/gradient_policy.jl` trains the same
policy (same inputs, scaling and limits) through the Julia arm model with the
`so101_calibrated_mixed` values: Levenberg-Marquardt on the tracking error, the Jacobian
from ForwardDiff, six training sequences of 4 s, 33 s on a laptop. Scored here in MuJoCo, a
different simulator from the one it trained in, it follows the targets to 1.7 mrad in the
mixed model and 2.3 in the other fitted one, against 5.5 and 5.8 for random search (100
rounds, about 2.5 minutes). Given three times the rounds (300, about 8 minutes), random
search reaches 4.98. The gradient policy also suffers less in the official model (22.7
against 50.3), so it relies less on one exact delay.

The table above is from the current `gradient_policy.jl`, which trains on 16 windows of
1.5 s cut from past the ease-in, with friction smoothed over 0.2 rad/s. Trained on whole
4 s sequences with the model's own friction, the search stalls on arms that saturate
often (one preset: 42 to 39 mrad); the windows and the smoother friction fix that. The
cost is 2.3 instead of 1.7 mrad in the mixed model, the gain 16.7 instead of 22.7 in the
official one, so the policy leans less on one model.

**One policy for other people's arms does not work on this one.** Trained by gradients on
the six presets (public LeRobot arms; started from the policy above, since from zero the
search stalls at 21 mrad), it follows the targets to 7.8 to 12.8 mrad on those six arms
and 34.8 on this one, worse than no policy (32.3). Random search trained on the same six
did worse still on this arm (66.9, `so101_learned_policy_arms.md`). Trained on this
arm's own fit, the same policy reaches 2.3. Trained on this arm's three fits together
(step, mixed, payload) it is no better than on the mixed fit alone (2.3), since the
three fits agree. `hardware/learned_policy.sh` runs both gradient policies on the real arm.
