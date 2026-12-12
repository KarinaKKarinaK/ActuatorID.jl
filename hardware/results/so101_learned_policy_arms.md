A policy trained on one arm, and one trained on all the other arms together, run on each arm
in MuJoCo: error to the targets, mrad RMS, five held-out sequences (`hardware/learned_policy.py arms`).
The other arms are the presets, fitted on public LeRobot datasets.

| Run on | No policy | Trained on this arm | Trained on the other six arms |
|---|---|---|---|
| this arm (mixed fit) | 32.3 | own arm | 66.9 |
| so100_svla_pickplace | 36.5 | 12.7 | 13.7 |
| so101_decisionfacts | 51.2 | 24.8 | 11.4 |
| so101_ilyagusev | 59.9 | 30.4 | 16.8 |
| so101_rebeldot | 45.4 | 17.8 | 9.5 |
| so101_robocolosseum | 44.7 | 15.7 | 8.6 |
| so101_youliangtan | 46.8 | 17.9 | 11.9 |

A policy trained on this arm halves the error or better on every other arm. One trained
on the six other arms together does better still on a seventh preset, but on this arm,
the only one measured directly rather than fitted from 30 frames per second, it is
twice as far off as no policy (66.9 against 32.3 mrad): it leads by more than this arm
needs. The presets are a good spread to train across, not a stand-in for fitting your
own arm.
