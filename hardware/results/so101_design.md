Predicted standard error of the shoulder pan's values after fitting the arm on one 20 s move,
in % of the value (`hardware/design_arm.jl`; noise 8.0 mrad, the values of so101_calibrated.toml).

| Move | kp | kv | damping | friction | limit | delay |
|---|---|---|---|---|---|---|
| arm_small, logged (in today's fit) | 44 | 44 | 175 | 44 | 17 | 34 |
| arm_big, logged (in today's fit) | 11 | 11 | 10 | 16 | 1 | 6 |
| pan only: steps of ±0.05 rad every 0.5 s | 48 | 35 | 303 | 40 | 23 | 0 |
| pan only: steps of ±0.2 rad every 0.8 s | 25 | 22 | 10 | 23 | 4 | 0 |
| pan only: sweep 0.3 to 4 Hz, ±0.05 rad | 50 | 2323 | 36643 | 40 | 2006 | 37 |
| pan only: sweep 0.3 to 4 Hz, ±0.15 rad | 6 | 6 | 13 | 19 | 1 | 4 |
