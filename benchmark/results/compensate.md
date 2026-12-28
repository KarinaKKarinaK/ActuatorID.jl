# Feedforward compensation in simulation

`benchmark/compensate.jl`, `julia --project -t 3`. Tracking error to the path, all joints, mrad RMS. "raw" sends the path itself as the commands; "compensated" sends `compensate`'s commands, designed in the day 1 model (library `sts3215-follower`). The columns after the first pair play the same commands in a model fitted on another day (day 2) and on the leader arm: what a model error does to the gain.

| Path | samples | raw, day 1 | compensated, day 1 | raw, day 2 | compensated, day 2 | raw, leader | compensated, leader | time, s |
|---|---|---|---|---|---|---|---|---|
| log mid_random1 (commands, first 10 s) | 1730 | 71.8 | 23.4 | 71.0 | 23.9 | 69.6 | 37.6 | 5.4 |
| log high_random1 (commands, first 10 s) | 1734 | 72.4 | 24.2 | 71.5 | 24.4 | 70.8 | 41.7 | 4.1 |
| log side_random1 (commands, first 10 s) | 1734 | 71.7 | 27.2 | 70.8 | 27.9 | 69.5 | 37.2 | 3.7 |
| log mid_steps (commands, first 10 s) | 1731 | 95.2 | 26.9 | 93.1 | 27.2 | 93.9 | 41.1 | 2.6 |
| log side_small (commands, first 10 s) | 1725 | 28.1 | 7.0 | 27.3 | 7.1 | 34.1 | 17.7 | 3.0 |
| log mid_small (commands, first 10 s) | 1733 | 28.2 | 6.8 | 27.3 | 6.9 | 34.2 | 17.0 | 3.5 |
| steps, 0.2 rad every 1 s | 1001 | 59.4 | 18.7 | 58.8 | 18.9 | 59.0 | 39.8 | 2.2 |
| sines, 0.3 rad at 1 Hz | 1001 | 97.3 | 7.7 | 94.2 | 8.3 | 89.8 | 23.1 | 4.6 |
| fast moves, 0.3 rad in 0.25 s | 1001 | 49.2 | 2.6 | 47.5 | 3.6 | 50.0 | 18.7 | 5.1 |
| all paths (RMS) | | 68.0 | 18.6 | 66.6 | 18.9 | 66.6 | 32.1 | |

## Against iterative learning control, on the path played on the real arm

The reference path of `hardware/sim_to_real_policy.py` (12 s of minimum-jerk moves, 100 Hz, mid pose). Commands designed in one model and played in each simulator, mrad RMS. "ILC" is that script's method ported to this simulator; "ILC in MuJoCo" is the file the real arm played (`commands_actuatorid_6logs.csv`, designed in MuJoCo with the day 2 values), so its real-arm number is measured.

| Commands | designed in | day 1 sim | day 2 sim | leader sim | real arm |
|---|---|---|---|---|---|
| path itself (plain) | nothing | 18.6 | 17.9 | 26.6 | 19.1 (3 runs) |
| ILC in MuJoCo | day 2, MuJoCo | 1.6 | 0.5 | 13.8 | 3.6 (6 runs) |
| ILC (1.2 s) | day 2 | 1.6 | 0.6 | 13.8 | not run |
| compensate (6.5 s) | day 2 | 1.4 | 0.3 | 13.8 | not run |
| ILC | day 1 | 0.5 | 1.5 | 13.3 | not run |
| compensate | day 1 | 0.7 | 1.6 | 13.5 | not run |

## What this says

- In the model it was designed in, compensation cuts the tracking error 3.7 times over these nine paths (68.0 to 18.6 mrad). The logged random and step commands are steps, which no arm can follow, so a large error is left on them; smooth paths (sines, fast minimum-jerk moves, the policy path) go from 18 to 97 mrad down to 0.3 to 8.
- The gain survives a model fitted on another day (66.6 to 18.9, and 17.9 to 1.6 on the policy path), because both days' fits of this follower are close. Against the leader arm's values, a different arm, about half of it is left (66.6 to 32.1; 26.6 to 13.5 on the policy path).
- Against the ILC that designed the real arm's commands, on the same path in the same simulator: a tie. In its own model compensate ends slightly lower (0.3 against 0.6 mrad, day 2), in the other day's model slightly higher (1.6 against 1.5), and it takes 6.5 s against 1.2 s. Model error, not the method, sets what is left: 0.3 mrad in the design model becomes 1.4 to 1.6 in the other day's, and the real arm played ILC commands to 3.6 mrad while both simulators predict 0.5 to 1.6.
- No compensated commands have been played on a real arm. Expect the real gain to be about that of the ILC row (19.1 to 3.6 mrad on this path), not the simulated one.
