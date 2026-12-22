# Tracking policies over 10 seeds, run in each other's models

`python hardware/policy_seeds.py so101_new_calib.xml out/`, 2026-12-22, 5 worker processes. Tracking error in
simulation, mrad RMS, mean +/- standard deviation over 10 training seeds. Rows: the values a policy is trained on.
Columns: the model it is then run in. Simulation only; the real-arm runs are in so101_learned_policy_both_tools.md.

| Trained on | run in actuatorid_2026_12_15 | run in actuatorid_2026_12_14_mixed | run in mujoco_sysid_2026_12_15 |
|---|---|---|---|
| actuatorid_2026_12_15 | 6.04 +/- 0.54 | 10.10 +/- 7.75 | 13.83 +/- 6.60 |
| actuatorid_2026_12_14_mixed | 5.85 +/- 0.74 | 5.81 +/- 0.66 | 7.97 +/- 2.30 |
| mujoco_sysid_2026_12_15 | 7.93 +/- 1.29 | 8.03 +/- 1.21 | 6.95 +/- 0.81 |

- Policies trained on the 2026-12-14 mixed fit stay within 5.8 to 8.0 mrad in all three models, with the smallest spread over seeds.
- Policies trained on the single-session 2026-12-15 fit do well in their own model but vary widely in the others (standard deviation 6.6 to 7.8 over seeds): check a policy in more than one fitted model.
