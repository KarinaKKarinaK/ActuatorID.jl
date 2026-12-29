# Public Koch arms (Dynamixel): stock model, other arms, own fit (2026-12-24)

Held-out error, mrad RMS, on episode 3 of each dataset (episodes 0 to 2 fitted), 40 arms, one per Hub user, all recorded with LeRobot before 0.2 and mapped to the model's zeros (actuatorid.convention.KOCH_OLD). Stock: low_cost_robot_arm.xml (MuJoCo Menagerie, Alexander Koch's arm; LeRobot's Koch v1.1 differs a little in its parts) replayed in MuJoCo 3.10.0 with its joint limits off (narrower than LeRobot's Koch reaches; 3 of the 40 held-out episodes stay within 0.05 rad of them, public_arms.py's rule, marked in). Others: per joint and value, the median of the other arms' fits (leave-one-out). Own: the arm's own fit (same session, a bound).

Checked 44 datasets with a permissive license, one per Hub user. Left out: 203 license None, 129 robot_type not koch, 113 another dataset of the same Hub user, 104 LeRobot 0.2 calibration (no place in the model), 99 fewer than 4 episodes, 21 joints, 15 fps 10, 9 fps 5, 3 simulated, 3 no meta/info.json, 2 fps 22, 2 fps 15, 2 over 0.25 rad past the model's joint ranges, 1 fps 20.

Correction (2026-12-30): `taotie1/koch_robot_v21` holds the same data as `danaaubakirova/koch_test` (identical rows below), so the table has 39 distinct arms. Without it, arm joints: median no model 58.4, stock 47.9, others 29.4, own fit 24.5; own fit beats stock on 38 of 39, others beat stock on 39 of 39 (the "others" medians still include the copy). `benchmark/koch_library.py` drops it.

## All six joints

| Dataset | License | No model | Stock | Others | Own fit |
|---|---|---|---|---|---|
| danaaubakirova/koch_test | apache-2.0 | 86.6 | 66.2 | 69.7 | 71.6 |
| hoffnung1208/koch_test_lego | apache-2.0 | 55.5 | 50.8 | 31.6 | 18.2 |
| dop0/koch_pick_terminal | apache-2.0 | 59.0 | 53.0 | 31.6 | 26.0 |
| hangwu/koch_pick_terminal | apache-2.0 | 71.0 | 60.3 | 52.2 | 54.2 |
| rgarreta/koch_pick_place_lego_v8 (in) | apache-2.0 | 78.2 | 55.1 | 54.6 | 50.4 |
| ryan-wwj/koch_test | apache-2.0 | 72.3 | 61.4 | 43.0 | 43.4 |
| Dongkkka/koch_arm_gripper_embodiment_dataset | apache-2.0 | 64.7 | 55.6 | 37.5 | 41.2 |
| hannesill/koch_pnp_2_blocks_2_bins_200 | apache-2.0 | 74.1 | 62.6 | 48.9 | 48.7 |
| jianqiang03/koch_test_1 | apache-2.0 | 73.1 | 72.8 | 55.6 | 61.4 |
| javasoup/koch_test_2025_2 | apache-2.0 | 52.7 | 44.4 | 25.1 | 22.5 |
| shashank2806/koch_test_8 | apache-2.0 | 54.9 | 52.3 | 40.9 | 41.2 |
| Margin2003/koch_test | apache-2.0 | 72.2 | 75.4 | 56.6 | 54.0 |
| RobotisSW/koch_test_positional_bias | apache-2.0 | 60.9 | 57.8 | 31.5 | 25.9 |
| dboemer/koch_50-samples | apache-2.0 | 94.7 | 70.8 | 73.2 | 68.3 |
| imatrixlee/koch_test | apache-2.0 | 105.4 | 90.1 | 89.1 | 78.5 |
| shin1107/koch_move_block_with_some_positions | apache-2.0 | 152.0 | 146.1 | 135.9 | 76.8 |
| Keeyii/koch_25 | apache-2.0 | 68.0 | 69.6 | 55.3 | 32.2 |
| WHHHHHHHHH/act_koch_test | apache-2.0 | 21.0 | 38.6 | 26.8 | 2.6 |
| Allen-488/koch_dataset_50 | apache-2.0 | 73.4 | 60.8 | 50.8 | 39.3 |
| Lugenbott/koch_1225 | apache-2.0 | 92.6 | 84.3 | 65.9 | 33.6 |
| gribok201/smolvla_koch4 | apache-2.0 | 62.7 | 53.5 | 49.6 | 49.6 |
| summer1000/koch_test_50 | apache-2.0 | 62.8 | 48.1 | 47.0 | 45.5 |
| lalalala0620/koch_blue_paper_tape (in) | apache-2.0 | 70.6 | 53.3 | 42.4 | 41.7 |
| jysim/koch_block_2025050614 | apache-2.0 | 87.5 | 69.3 | 59.5 | 51.5 |
| lipsop/koch_test | apache-2.0 | 48.0 | 38.4 | 37.4 | 37.1 |
| ssaito/koch_test_104 | apache-2.0 | 56.1 | 54.0 | 38.1 | 34.9 |
| Zhaoting123/koch_cleanDesk_ | apache-2.0 | 40.9 | 35.3 | 31.7 | 29.4 |
| Jamesbass/koch_peg6 | apache-2.0 | 104.8 | 91.4 | 92.6 | 54.8 |
| Aperhay/eval_kochv1.1_lerobot_2.1 | apache-2.0 | 54.7 | 48.9 | 30.7 | 26.9 |
| TFBOT2025/koch_test2 | apache-2.0 | 95.1 | 89.6 | 49.0 | 42.6 |
| meteorinc/koch_tea (in) | apache-2.0 | 44.2 | 33.6 | 26.8 | 18.9 |
| ejbtang/koch_test | apache-2.0 | 58.3 | 45.4 | 40.6 | 38.9 |
| symkg/koch_test1 | apache-2.0 | 107.4 | 80.0 | 92.7 | 67.3 |
| taotie1/koch_robot_v21 | apache-2.0 | 86.6 | 66.2 | 69.7 | 71.6 |
| arclabmit/eval_koch_act_cubebin_distractors | apache-2.0 | 313.7 | 525.8 | 148.7 | 88.9 |
| renjielv030/koch_test | apache-2.0 | 52.7 | 53.7 | 42.1 | 19.2 |
| rzc2399/koch_test | apache-2.0 | 61.0 | 52.5 | 41.6 | 33.7 |
| chenxing1234567890/eval_koch_test3 | apache-2.0 | 61.8 | 53.3 | 39.5 | 39.2 |
| thewisp/koch_test | apache-2.0 | 78.7 | 64.0 | 41.7 | 37.1 |
| ROI-su7/koch_classification | apache-2.0 | 85.9 | 90.6 | 60.2 | 49.9 |
| median (40) | | 70.8 | 59.0 | 47.9 | 41.5 |

- stock beats no model on 34 of 40
- others beat stock on 35 of 40
- own fit beats stock on 38 of 40
- own fit beats no model on 40 of 40
- own fit beats others on 33 of 40
- inside the model's ranges (3 arms): median none 70.6, stock 53.3, others 42.4, own 41.7; stock beats no model on 3 of 3; others beat stock on 3 of 3; own fit beats stock on 3 of 3; own fit beats no model on 3 of 3; own fit beats others on 3 of 3

## Arm joints, no gripper

| Dataset | License | No model | Stock | Others | Own fit |
|---|---|---|---|---|---|
| danaaubakirova/koch_test | apache-2.0 | 59.6 | 43.0 | 38.7 | 40.3 |
| hoffnung1208/koch_test_lego | apache-2.0 | 58.9 | 52.7 | 28.7 | 18.4 |
| dop0/koch_pick_terminal | apache-2.0 | 62.8 | 56.5 | 33.2 | 26.1 |
| hangwu/koch_pick_terminal | apache-2.0 | 59.5 | 58.8 | 41.1 | 34.9 |
| rgarreta/koch_pick_place_lego_v8 (in) | apache-2.0 | 56.0 | 42.5 | 21.7 | 15.4 |
| ryan-wwj/koch_test | apache-2.0 | 60.7 | 55.7 | 27.9 | 33.1 |
| Dongkkka/koch_arm_gripper_embodiment_dataset | apache-2.0 | 61.9 | 51.0 | 32.8 | 40.1 |
| hannesill/koch_pnp_2_blocks_2_bins_200 | apache-2.0 | 57.6 | 37.8 | 19.1 | 16.7 |
| jianqiang03/koch_test_1 | apache-2.0 | 50.6 | 56.6 | 25.4 | 26.6 |
| javasoup/koch_test_2025_2 | apache-2.0 | 54.3 | 45.0 | 23.7 | 19.2 |
| shashank2806/koch_test_8 | apache-2.0 | 35.6 | 30.9 | 15.0 | 13.5 |
| Margin2003/koch_test | apache-2.0 | 47.9 | 53.7 | 24.1 | 22.9 |
| RobotisSW/koch_test_positional_bias | apache-2.0 | 61.1 | 57.1 | 27.7 | 22.0 |
| dboemer/koch_50-samples | apache-2.0 | 60.7 | 47.9 | 27.4 | 17.0 |
| imatrixlee/koch_test | apache-2.0 | 76.7 | 65.4 | 51.8 | 49.7 |
| shin1107/koch_move_block_with_some_positions | apache-2.0 | 65.4 | 47.7 | 29.8 | 26.1 |
| Keeyii/koch_25 | apache-2.0 | 33.8 | 36.8 | 17.0 | 10.5 |
| WHHHHHHHHH/act_koch_test | apache-2.0 | 23.0 | 42.3 | 29.4 | 2.8 |
| Allen-488/koch_dataset_50 | apache-2.0 | 69.8 | 58.6 | 43.3 | 31.0 |
| Lugenbott/koch_1225 | apache-2.0 | 74.7 | 62.2 | 37.9 | 31.7 |
| gribok201/smolvla_koch4 | apache-2.0 | 58.0 | 44.6 | 43.7 | 46.2 |
| summer1000/koch_test_50 | apache-2.0 | 47.3 | 44.0 | 27.9 | 28.6 |
| lalalala0620/koch_blue_paper_tape (in) | apache-2.0 | 66.2 | 45.9 | 32.6 | 23.6 |
| jysim/koch_block_2025050614 | apache-2.0 | 64.2 | 34.4 | 21.6 | 19.4 |
| lipsop/koch_test | apache-2.0 | 51.5 | 41.1 | 39.8 | 39.6 |
| ssaito/koch_test_104 | apache-2.0 | 58.1 | 55.9 | 39.1 | 35.8 |
| Zhaoting123/koch_cleanDesk_ | apache-2.0 | 33.5 | 30.6 | 21.9 | 20.2 |
| Jamesbass/koch_peg6 | apache-2.0 | 55.5 | 46.7 | 40.6 | 29.7 |
| Aperhay/eval_kochv1.1_lerobot_2.1 | apache-2.0 | 53.7 | 47.6 | 28.0 | 24.5 |
| TFBOT2025/koch_test2 | apache-2.0 | 99.9 | 94.5 | 47.2 | 32.8 |
| meteorinc/koch_tea (in) | apache-2.0 | 41.1 | 31.5 | 20.7 | 16.1 |
| ejbtang/koch_test | apache-2.0 | 44.5 | 37.5 | 20.4 | 20.8 |
| symkg/koch_test1 | apache-2.0 | 44.0 | 35.0 | 21.3 | 21.3 |
| taotie1/koch_robot_v21 | apache-2.0 | 59.6 | 43.0 | 38.7 | 40.3 |
| arclabmit/eval_koch_act_cubebin_distractors | apache-2.0 | 329.1 | 567.5 | 131.4 | 29.7 |
| renjielv030/koch_test | apache-2.0 | 52.6 | 57.5 | 42.6 | 13.9 |
| rzc2399/koch_test | apache-2.0 | 58.4 | 48.2 | 38.9 | 28.5 |
| chenxing1234567890/eval_koch_test3 | apache-2.0 | 62.1 | 53.8 | 39.7 | 39.2 |
| thewisp/koch_test | apache-2.0 | 77.5 | 67.4 | 33.6 | 24.5 |
| ROI-su7/koch_classification | apache-2.0 | 63.3 | 71.5 | 26.0 | 17.8 |
| median (40) | | 58.6 | 47.8 | 29.6 | 25.3 |

- stock beats no model on 33 of 40
- others beat stock on 40 of 40
- own fit beats stock on 39 of 40
- own fit beats no model on 40 of 40
- own fit beats others on 31 of 40
- inside the model's ranges (3 arms): median none 56.0, stock 42.5, others 21.7, own 16.1; stock beats no model on 3 of 3; others beat stock on 3 of 3; own fit beats stock on 3 of 3; own fit beats no model on 3 of 3; own fit beats others on 3 of 3

## Command

```sh
git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie
cd python
python ../benchmark/public_arms_dynamixel.py --model path/to/mujoco_menagerie/low_cost_robot_arm/low_cost_robot_arm.xml --fits fits --arms 40 --scan 1000 --report ../benchmark/results/public_arms_dynamixel.md
```
