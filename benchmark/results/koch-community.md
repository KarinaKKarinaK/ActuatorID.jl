# Koch community entry: library:koch-community (2026-12-29)

Per joint and value, the median of plain fits of 40 public Koch v1.1 LeRobot datasets (Dynamixel XL430/XL330), one per Hub user, recorded with LeRobot before 0.2 and mapped to the Menagerie model's zeros. Held-out error, mrad RMS, on episode 3 of each dataset (episodes 0 to 2 fitted), scored with values that never saw that dataset: loo is the median of the other arms' fits, split the median of the other half's fits. Stock: low_cost_robot_arm.xml (MuJoCo Menagerie) in MuJoCo 4.2.0, joint limits off. Own: the arm's own fit (same session, a bound). Script: benchmark/koch_library.py.

Checked 44 datasets with a permissive license. Left out: 203 license None, 129 robot_type not koch, 113 another dataset of the same Hub user, 104 LeRobot 0.2 calibration (no place in the model), 99 fewer than 4 episodes, 21 joints, 15 fps 10, 9 fps 5, 3 simulated, 3 no meta/info.json, 2 fps 22, 2 fps 15, 2 over 0.25 rad past the model's joint ranges, 1 fps 20, 1 same data as another dataset.

## All six joints

| Dataset | No model | Stock | loo | split | Own fit |
|---|---|---|---|---|---|
| danaaubakirova/koch_test | 86.6 | 66.2 | 69.8 | 69.4 | 71.6 |
| dop0/koch_pick_terminal | 59.0 | 53.0 | 31.9 | 39.9 | 26.0 |
| hoffnung1208/koch_test_lego | 55.5 | 50.8 | 32.8 | 30.8 | 18.2 |
| hangwu/koch_pick_terminal | 71.0 | 60.3 | 53.7 | 60.0 | 54.2 |
| rgarreta/koch_pick_place_lego_v8 | 78.2 | 55.1 | 54.6 | 53.6 | 50.4 |
| javasoup/koch_test_2025_2 | 52.7 | 44.4 | 25.0 | 39.7 | 22.5 |
| Dongkkka/koch_arm_gripper_embodiment_dataset | 64.7 | 55.8 | 41.6 | 39.6 | 41.2 |
| jianqiang03/koch_test_1 | 73.1 | 72.8 | 55.1 | 58.3 | 61.4 |
| dboemer/koch_50-samples | 94.7 | 70.8 | 73.0 | 71.8 | 68.3 |
| hannesill/koch_pnp_2_blocks_2_bins_200 | 74.1 | 62.6 | 48.8 | 54.8 | 48.7 |
| ryan-wwj/koch_test | 72.3 | 61.4 | 42.9 | 42.5 | 43.4 |
| RobotisSW/koch_test_positional_bias | 60.9 | 57.5 | 31.5 | 47.1 | 25.9 |
| Margin2003/koch_test | 72.2 | 75.4 | 56.5 | 55.4 | 54.0 |
| Keeyii/koch_25 | 68.0 | 69.6 | 55.6 | 57.2 | 32.2 |
| gribok201/smolvla_koch4 | 62.7 | 53.5 | 49.9 | 51.0 | 49.6 |
| WHHHHHHHHH/act_koch_test | 21.0 | 38.6 | 27.8 | 29.6 | 2.6 |
| imatrixlee/koch_test | 105.4 | 90.1 | 89.4 | 90.8 | 78.5 |
| Allen-488/koch_dataset_50 | 73.4 | 60.8 | 53.9 | 60.5 | 39.3 |
| shin1107/koch_move_block_with_some_positions | 152.0 | 146.1 | 134.8 | 134.6 | 76.8 |
| Lugenbott/koch_1225 | 92.6 | 84.3 | 65.4 | 78.2 | 33.6 |
| shashank2806/koch_test_8 | 54.9 | 52.3 | 40.1 | 39.9 | 41.2 |
| jysim/koch_block_2025050614 | 87.5 | 69.3 | 60.3 | 67.5 | 51.5 |
| lalalala0620/koch_blue_paper_tape | 70.6 | 53.3 | 42.1 | 42.0 | 41.7 |
| ssaito/koch_test_104 | 56.1 | 54.0 | 38.1 | 39.4 | 34.9 |
| summer1000/koch_test_50 | 62.8 | 48.1 | 48.2 | 47.9 | 45.5 |
| TFBOT2025/eval_koch_test0309 | 86.1 | 42.2 | 28.9 | 63.4 | 26.8 |
| Aperhay/eval_kochv1.1_lerobot_2.1 | 54.7 | 48.9 | 30.4 | 31.2 | 26.9 |
| ROI-su7/koch_test01 | 54.8 | 58.1 | 32.1 | 35.5 | 33.8 |
| lipsop/koch_test | 48.0 | 38.4 | 37.9 | 38.6 | 37.1 |
| meteorinc/koch_tea | 44.2 | 33.6 | 27.2 | 33.9 | 18.9 |
| Jamesbass/koch_peg6 | 104.8 | 91.4 | 92.3 | 91.7 | 54.8 |
| chenxing1234567890/eval_koch_test2 | 68.7 | 50.9 | 40.6 | 54.4 | 29.7 |
| Zhaoting123/koch_cleanDesk_ | 40.9 | 35.3 | 31.6 | 30.5 | 29.4 |
| renjielv030/koch_test | 52.7 | 57.6 | 42.3 | 43.8 | 19.2 |
| ejbtang/koch_test | 58.3 | 45.4 | 40.7 | 39.7 | 38.9 |
| arclabmit/eval_koch_act_cubebin_distractors | 313.7 | 525.9 | 131.1 | 271.9 | 88.9 |
| thewisp/koch_test | 78.7 | 64.0 | 41.8 | 42.7 | 37.1 |
| symkg/koch_test1 | 107.4 | 80.0 | 92.5 | 96.0 | 67.3 |
| rzc2399/koch_test | 61.0 | 52.5 | 41.7 | 40.9 | 33.7 |
| jainamit/koch_realcube1 | 44.8 | 39.2 | 33.1 | 33.5 | 47.9 |
| median (40) | 68.3 | 56.7 | 42.2 | 47.5 | 40.2 |

- loo beats stock on 35 of 40, no model on 39
- split beats stock on 31 of 40, no model on 39
- own fit beats loo on 33 of 40

## Arm joints, no gripper

| Dataset | No model | Stock | loo | split | Own fit |
|---|---|---|---|---|---|
| danaaubakirova/koch_test | 59.6 | 43.0 | 38.5 | 39.4 | 40.3 |
| dop0/koch_pick_terminal | 62.8 | 56.5 | 33.5 | 42.5 | 26.1 |
| hoffnung1208/koch_test_lego | 58.9 | 52.7 | 29.7 | 29.0 | 18.4 |
| hangwu/koch_pick_terminal | 59.5 | 58.8 | 41.9 | 44.7 | 34.9 |
| rgarreta/koch_pick_place_lego_v8 | 56.0 | 42.5 | 22.5 | 21.9 | 15.4 |
| javasoup/koch_test_2025_2 | 54.3 | 45.0 | 23.8 | 40.4 | 19.2 |
| Dongkkka/koch_arm_gripper_embodiment_dataset | 61.9 | 51.2 | 33.0 | 34.0 | 40.1 |
| jianqiang03/koch_test_1 | 50.6 | 56.6 | 25.7 | 29.0 | 26.6 |
| dboemer/koch_50-samples | 60.7 | 47.9 | 27.7 | 28.9 | 17.0 |
| hannesill/koch_pnp_2_blocks_2_bins_200 | 57.6 | 37.8 | 18.5 | 29.9 | 16.7 |
| ryan-wwj/koch_test | 60.7 | 55.7 | 27.9 | 28.1 | 33.1 |
| RobotisSW/koch_test_positional_bias | 61.1 | 56.7 | 27.9 | 46.2 | 22.0 |
| Margin2003/koch_test | 47.9 | 53.7 | 24.3 | 23.9 | 22.9 |
| Keeyii/koch_25 | 33.8 | 36.8 | 17.0 | 17.2 | 10.5 |
| gribok201/smolvla_koch4 | 58.0 | 44.5 | 44.2 | 45.4 | 46.2 |
| WHHHHHHHHH/act_koch_test | 23.0 | 42.3 | 30.4 | 32.4 | 2.8 |
| imatrixlee/koch_test | 76.7 | 65.4 | 52.3 | 53.5 | 49.7 |
| Allen-488/koch_dataset_50 | 69.8 | 58.6 | 43.8 | 47.9 | 31.0 |
| shin1107/koch_move_block_with_some_positions | 65.4 | 47.7 | 29.5 | 30.4 | 26.1 |
| Lugenbott/koch_1225 | 74.7 | 62.2 | 37.0 | 59.3 | 31.7 |
| shashank2806/koch_test_8 | 35.6 | 30.9 | 14.8 | 14.5 | 13.5 |
| jysim/koch_block_2025050614 | 64.2 | 34.4 | 22.0 | 31.3 | 19.4 |
| lalalala0620/koch_blue_paper_tape | 66.2 | 45.9 | 32.9 | 33.3 | 23.6 |
| ssaito/koch_test_104 | 58.1 | 55.9 | 39.1 | 40.0 | 35.8 |
| summer1000/koch_test_50 | 47.3 | 44.0 | 28.4 | 29.4 | 28.6 |
| TFBOT2025/eval_koch_test0309 | 91.4 | 44.7 | 27.5 | 66.4 | 28.0 |
| Aperhay/eval_kochv1.1_lerobot_2.1 | 53.7 | 47.6 | 28.0 | 29.6 | 24.5 |
| ROI-su7/koch_test01 | 51.9 | 56.6 | 28.4 | 31.4 | 29.2 |
| lipsop/koch_test | 51.5 | 41.1 | 40.4 | 40.9 | 39.6 |
| meteorinc/koch_tea | 41.1 | 31.5 | 20.9 | 24.5 | 16.1 |
| Jamesbass/koch_peg6 | 55.5 | 46.7 | 40.4 | 41.9 | 29.7 |
| chenxing1234567890/eval_koch_test2 | 71.8 | 53.0 | 40.4 | 55.2 | 32.0 |
| Zhaoting123/koch_cleanDesk_ | 33.5 | 30.6 | 21.9 | 21.1 | 20.2 |
| renjielv030/koch_test | 52.6 | 61.5 | 42.9 | 43.9 | 13.9 |
| ejbtang/koch_test | 44.5 | 37.5 | 20.6 | 21.4 | 20.8 |
| arclabmit/eval_koch_act_cubebin_distractors | 329.1 | 567.6 | 106.4 | 281.8 | 29.7 |
| thewisp/koch_test | 77.5 | 67.3 | 33.7 | 35.1 | 24.5 |
| symkg/koch_test1 | 44.0 | 35.1 | 21.7 | 23.6 | 21.3 |
| rzc2399/koch_test | 58.4 | 48.2 | 39.2 | 38.6 | 28.5 |
| jainamit/koch_realcube1 | 47.9 | 42.2 | 35.2 | 35.3 | 33.1 |
| median (40) | 58.1 | 47.6 | 29.6 | 33.6 | 26.1 |

- loo beats stock on 40 of 40, no model on 39
- split beats stock on 37 of 40, no model on 39
- own fit beats loo on 31 of 40

## Command

```sh
git clone --depth 1 https://github.com/google-deepmind/mujoco_menagerie
cd python
python ../benchmark/koch_library.py --model path/to/mujoco_menagerie/low_cost_robot_arm/low_cost_robot_arm.xml --fits fits --arms 40 --scan 1000 --write --report ../benchmark/results/koch-community.md
```
