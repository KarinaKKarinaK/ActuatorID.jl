Refit rounds in simulation: a MuJoCo arm with another arm's fitted values stands in for the
real one (`learned_policy.py log`, angles rounded to whole encoder counts). Each round runs
the policy on it three times for 12 s, refits on those logs (`refit_policy.jl`, starting
from the previous values) and trains the policy again (`gradient_policy.jl`, starting from
the previous policy). Error to the targets on the stand-in arm, mrad RMS, five held-out
sequences of 12 s.

| Stand-in arm | Round 0: policy from this arm | Round 1 | Round 2 | Round 3 | Trained on the stand-in's own values |
|---|---|---|---|---|---|
| so101_rebeldot | 14.1 | 5.9 | 5.9 | 5.9 | 3.2 |
| so101_decisionfacts | 19.4 | 19.4 | 19.4 | 19.4 | 23.6 |

- One round is enough: on rebeldot it removes most of the error, and the refit recovers
  the gains and delays almost exactly (elbow kp 16.6 against 16.5, delay 17.9 against
  16.2 ms). Torque limits stay off, since tracking never saturates. Pooling all three
  rounds' logs gives the same 5.9.
- On decisionfacts nothing improves, and training on its own values makes it worse: for
  that arm the Julia simulator and MuJoCo disagree (it was fitted with another arm
  description), so this is a gap between simulators, not a failure of the round.
- On the real arm: `sh hardware/refit_round.sh 1`, then `python hardware/learned_policy.py score`.

Also tried: training on the empty arm and the arm holding 250 g together. In MuJoCo it
follows the targets to 4.8 instead of 7.8 mrad with the payload fit, but 4.2 instead of 2.3
on the empty arm and 8.1 instead of 6.2 with the empty-arm fit holding 250 g. The policy
trained on the empty arm alone already copes with the payload (6 to 8 against 37 to 39 with
no policy), so it is not on the real-arm list.
