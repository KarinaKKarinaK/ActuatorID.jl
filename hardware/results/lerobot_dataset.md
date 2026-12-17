Six episodes of lerobot/svla_so101_pickplace (Hugging Face hub, an SO-100 follower teleoperated at 30 frames per second),
converted with a nominal joint range of 200 degrees. Fitted on episodes 0 to 3, error on episodes 4 and 5 in nominal mrad RMS.
The gripper closes on objects in these episodes, which no actuator model predicts.
Converted with `hardware/lerobot_to_csv.py` and fitted with `julia --project -t auto hardware/fit_lerobot.jl episodes`
(commands in that script's header).

| Joint | No model | Fitted | Time constant, ms | Delay, ms |
|---|---|---|---|---|
| shoulder_pan | 108.8 | 3.5 | 44 ± 1 | 53 ± 1 |
| shoulder_lift | 139.7 | 16.5 | 42 ± 6 | 63 ± 7 |
| elbow_flex | 108.0 | 18.4 | 60 ± 5 | 0 ± Inf |
| wrist_flex | 90.2 | 4.3 | 52 ± 2 | 42 ± 2 |
| wrist_roll | 42.5 | 2.4 | 53 ± 5 | 44 ± 4 |
| gripper | 146.8 | 74.8 | 18 ± Inf | 32 ± 12 |
