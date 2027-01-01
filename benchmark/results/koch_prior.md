# Koch Hub fits: start at the community values with a prior toward them

Held-out error, mrad RMS, episode 3 of each of the 40 arms of library:koch-community (episodes 0 to 2 fitted; LeRobot before 0.2 data, Dynamixel, 30 fps). Plain: the stored fit of benchmark/koch_library.py (`actuatorid calibrate --servos dynamixel`, neutral start, no prior). Community: the median of the other arms' fits (leave-one-out), unfitted; the same entry is the start and the prior target, so no arm sees its own fit. Start: community start, no prior. Prior: the weight (0.0, 0.001, 0.003, 0.01, 0.03 rad) that scored best on episode 2 with episodes 0 and 1 fitted, then refitted on 0 to 2. Episode 3 never picks anything. Script: benchmark/koch_prior.py.

| | Plain | Community | Start | Prior |
|---|---|---|---|---|
| median, all six joints (40) | 40.2 | 42.2 | 38.1 | 37.3 |
| median, arm joints (40) | 26.1 | 29.6 | 27.9 | 24.3 |

- all joints: prior beats plain on 23 of 40, community on 37 of 40; plain beats community on 33 of 40
- all joints: start alone beats plain on 23 of 40, community on 36 of 40; prior beats start on 14 of 40
- arm joints: prior beats plain on 20 of 40, community on 35 of 40
- weights chosen: 0.0 on 16, 0.001 on 11, 0.003 on 8, 0.01 on 4, 0.03 on 1
- median time per arm (six or seven fits, download cached): 45 s

Rule: adopt if the prior's median (all joints) is more than 0.2 mrad under plain and it beats plain on more than half of the arms. Here: +2.9 mrad, 23 of 40: adopted.

| Dataset | Plain | Community | Start | Prior | Weight |
|---|---|---|---|---|---|
| danaaubakirova/koch_test | 71.6 | 69.8 | 64.2 | 60.0 | 0.001 |
| dop0/koch_pick_terminal | 26.0 | 31.9 | 25.8 | 25.8 | 0.0 |
| hoffnung1208/koch_test_lego | 18.2 | 32.8 | 18.0 | 17.9 | 0.001 |
| hangwu/koch_pick_terminal | 54.2 | 53.7 | 46.5 | 46.0 | 0.01 |
| rgarreta/koch_pick_place_lego_v8 | 50.4 | 54.6 | 47.3 | 47.3 | 0.0 |
| javasoup/koch_test_2025_2 | 22.5 | 25.0 | 22.9 | 21.8 | 0.003 |
| Dongkkka/koch_arm_gripper_embodiment_dataset | 41.2 | 41.6 | 35.6 | 34.7 | 0.003 |
| jianqiang03/koch_test_1 | 61.4 | 55.1 | 51.4 | 51.4 | 0.0 |
| dboemer/koch_50-samples | 68.3 | 73.0 | 62.4 | 62.8 | 0.001 |
| hannesill/koch_pnp_2_blocks_2_bins_200 | 48.7 | 48.8 | 44.6 | 44.6 | 0.0 |
| ryan-wwj/koch_test | 43.4 | 42.9 | 52.5 | 36.9 | 0.001 |
| RobotisSW/koch_test_positional_bias | 25.9 | 31.5 | 25.0 | 25.1 | 0.001 |
| Margin2003/koch_test | 54.0 | 56.5 | 53.0 | 53.5 | 0.001 |
| Keeyii/koch_25 | 32.2 | 55.6 | 38.1 | 38.1 | 0.001 |
| gribok201/smolvla_koch4 | 49.6 | 49.9 | 46.7 | 46.7 | 0.0 |
| WHHHHHHHHH/act_koch_test | 2.6 | 27.8 | 2.6 | 2.6 | 0.0 |
| imatrixlee/koch_test | 78.5 | 89.4 | 69.5 | 83.9 | 0.003 |
| Allen-488/koch_dataset_50 | 39.3 | 53.9 | 44.3 | 44.3 | 0.0 |
| shin1107/koch_move_block_with_some_positions | 76.8 | 134.8 | 81.2 | 128.0 | 0.003 |
| Lugenbott/koch_1225 | 33.6 | 65.4 | 30.1 | 37.0 | 0.003 |
| shashank2806/koch_test_8 | 41.2 | 40.1 | 36.4 | 37.5 | 0.01 |
| jysim/koch_block_2025050614 | 51.5 | 60.3 | 48.9 | 48.8 | 0.003 |
| lalalala0620/koch_blue_paper_tape | 41.7 | 42.1 | 40.0 | 34.8 | 0.03 |
| ssaito/koch_test_104 | 34.9 | 38.1 | 37.5 | 35.6 | 0.001 |
| summer1000/koch_test_50 | 45.5 | 48.2 | 43.7 | 43.7 | 0.0 |
| TFBOT2025/eval_koch_test0309 | 26.8 | 28.9 | 38.1 | 38.1 | 0.0 |
| Aperhay/eval_kochv1.1_lerobot_2.1 | 26.9 | 30.4 | 29.4 | 27.4 | 0.001 |
| ROI-su7/koch_test01 | 33.8 | 32.1 | 36.4 | 36.4 | 0.0 |
| lipsop/koch_test | 37.1 | 37.9 | 36.9 | 33.8 | 0.01 |
| meteorinc/koch_tea | 18.9 | 27.2 | 18.9 | 18.9 | 0.0 |
| Jamesbass/koch_peg6 | 54.8 | 92.3 | 40.0 | 40.0 | 0.0 |
| chenxing1234567890/eval_koch_test2 | 29.7 | 40.6 | 36.8 | 36.8 | 0.0 |
| Zhaoting123/koch_cleanDesk_ | 29.4 | 31.6 | 30.8 | 30.8 | 0.01 |
| renjielv030/koch_test | 19.2 | 42.3 | 19.1 | 19.1 | 0.0 |
| ejbtang/koch_test | 38.9 | 40.7 | 35.1 | 35.3 | 0.001 |
| arclabmit/eval_koch_act_cubebin_distractors | 88.9 | 131.1 | 100.4 | 100.4 | 0.003 |
| thewisp/koch_test | 37.1 | 41.8 | 37.1 | 37.1 | 0.0 |
| symkg/koch_test1 | 67.3 | 92.5 | 71.3 | 70.1 | 0.001 |
| rzc2399/koch_test | 33.7 | 41.7 | 38.9 | 39.1 | 0.003 |
| jainamit/koch_realcube1 | 47.9 | 33.1 | 36.1 | 36.1 | 0.0 |

```sh
cd python
python ../benchmark/koch_library.py --model path/to/mujoco_menagerie/low_cost_robot_arm/low_cost_robot_arm.xml --fits fits
python ../benchmark/koch_prior.py --fits fits --out koch_prior.jsonl --report ../benchmark/results/koch_prior.md
```
