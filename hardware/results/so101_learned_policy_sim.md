Each policy run in each model on five held-out target sequences of 12 s: error to the targets,
mrad RMS (`hardware/learned_policy.py sim`). The fitted models stand in for the real arm here.

| Policy | run in official | run in actuatorid | run in actuatorid_mixed |
|---|---|---|---|
| none (command = target) | 5.5 | 31.2 | 32.3 |
| trained in official | 5.5 | 31.2 | 32.3 |
| trained in actuatorid | 64.6 | 6.3 | 6.9 |
| trained in actuatorid_mixed | 50.3 | 5.8 | 5.5 |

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
