# Public SO-100/SO-101 arms: stock model, community entry, own fit (2026-12-23)

Held-out error, mrad RMS, on episode 3 of each dataset (episodes 0 to 2 fitted), 60 arms, one per Hub user. Stock: so101_new_calib.xml replayed in MuJoCo 4.2.0. Community: library:sts3215-community; rows marked loo are arms in its source list, scored with the median of the other source arms' fits. Rows marked old (36 arms) were recorded with LeRobot before 0.2's calibration and are mapped to the model's zeros (actuatorid.convention).

Checked 64 datasets with a permissive license, one per Hub user. Left out: 73 another dataset of the same Hub user, 4 outside the model's joint ranges.

## All six joints

| Dataset | License | No model | Stock | Community | Own fit |
|---|---|---|---|---|---|
| Stevenyu8888/so101_3d_grab (old) | apache-2.0 | 49.3 | 42.9 | 28.2 | 167.9 |
| ReubenLim/so101_ball_in_cup (old) | apache-2.0 | 40.7 | 37.2 | 18.1 (loo) | 19.7 |
| StrandsAgents/so101_arm1_fill_trim | apache-2.0 | 84.0 | 69.7 | 38.5 (loo) | 39.6 |
| VoicAndrei/so100_cubes_noaptea_companiilor_2 (old) | apache-2.0 | 86.2 | 72.8 | 37.2 (loo) | 26.6 |
| aaronsu11/so100_lego (old) | apache-2.0 | 37.5 | 30.7 | 13.0 (loo) | 25.7 |
| sergiov2000/test_red_50_episodes (old) | apache-2.0 | 39.6 | 34.7 | 22.3 | 76.4 |
| Odog16/so100_cube_stacking_v1 (old) | apache-2.0 | 42.6 | 33.3 | 18.8 (loo) | 15.4 |
| lerobot/svla_so100_pickplace | apache-2.0 | 42.8 | 36.7 | 20.0 (loo) | 19.5 |
| 00ri/so100_battery (old) | apache-2.0 | 36.4 | 29.7 | 13.2 (loo) | 13.2 |
| dragon-95/so100_sorting (old) | apache-2.0 | 132.5 | 125.3 | 124.6 | 87.0 |
| pranavsaroha/so100_medicine_0602 (old) | apache-2.0 | 52.4 | 47.7 | 27.1 (loo) | 22.6 |
| Loki0929/so100_lan (old) | apache-2.0 | 103.5 | 82.3 | 43.9 (loo) | 22.3 |
| vasco281204/so101-stack-blocks-failure-correction | apache-2.0 | 70.2 | 65.3 | 40.4 | 71.4 |
| cagataydev/so101-tic-tac-toe | apache-2.0 | 48.0 | 40.9 | 13.2 (loo) | 18.1 |
| zsoo0o/so101_color_cup_3task_148eps | apache-2.0 | 113.2 | 96.7 | 44.3 (loo) | 22.1 |
| SalZa2004/so101_stack_cubes_depth | apache-2.0 | 102.2 | 89.3 | 50.4 (loo) | 34.1 |
| jmhf46/so101_push_v2 | apache-2.0 | 38.5 | 33.4 | 7.5 (loo) | 7.8 |
| 356c/so100_nut_test_11 (old) | apache-2.0 | 47.6 | 43.0 | 33.2 (loo) | 37.0 |
| slowturtle99/so100_dataset_2 (old) | apache-2.0 | 73.2 | 61.3 | 27.4 (loo) | 26.7 |
| shreyasgite/so100_base_env (old) | apache-2.0 | 64.6 | 56.6 | 25.1 (loo) | 20.6 |
| SahilChande/so100_pick_carrot (old) | apache-2.0 | 52.6 | 45.0 | 21.9 (loo) | 25.4 |
| danaaubakirova/so100_v2_task_3 (old) | apache-2.0 | 66.4 | 60.6 | 43.5 (loo) | 37.3 |
| WY1007/so101_cylinder_v2_20261126_112009 | apache-2.0 | 54.0 | 109.1 | 37.4 (loo) | 41.9 |
| dobri420/pick-cube-so101 | apache-2.0 | 109.2 | 97.7 | 42.7 (loo) | 42.9 |
| boyangs235/so100-Put_square_into_area (old) | apache-2.0 | 62.4 | 58.4 | 45.0 (loo) | 42.1 |
| jiuyal2/so100_marker (old) | apache-2.0 | 59.7 | 49.2 | 20.2 (loo) | 24.9 |
| geonmin-kim/SO101-lv4-3color-cube-mat-to-mat-no-human-reset-v1 | apache-2.0 | 74.1 | 63.5 | 18.9 (loo) | 17.2 |
| maximilienroberti/so100_lego_red_box (old) | apache-2.0 | 89.1 | 76.3 | 55.4 (loo) | 22.9 |
| nevertmr/so101_coffee_rollouts | apache-2.0 | 178.9 | 105.3 | 44.8 (loo) | 15.1 |
| SharkDan/so100_test_f1 (old) | apache-2.0 | 27.5 | 22.3 | 12.8 (loo) | 10.5 |
| Sah1lMane/so101_pick_three | apache-2.0 | 52.4 | 44.8 | 12.5 (loo) | 11.4 |
| bjb7/so101_berm_build_test_1 (old) | apache-2.0 | 79.1 | 70.8 | 35.5 (loo) | 23.5 |
| nikodembartnik/so101_pencil_holder_2 | apache-2.0 | 59.7 | 52.0 | 10.8 (loo) | 11.4 |
| apayan/so100_ball8 (old) | apache-2.0 | 65.4 | 63.1 | 52.4 | 70.2 |
| Akhila2895/so101_ball_cup_20261206_163240 | apache-2.0 | 59.5 | 52.1 | 21.3 (loo) | 22.1 |
| Deviant65/so101_redcube_3new | apache-2.0 | 51.4 | 46.8 | 30.9 (loo) | 34.6 |
| dmowns/so101_pick_place_items | apache-2.0 | 54.5 | 73.0 | 27.7 (loo) | 18.5 |
| LeRobot-worldwide-hackathon/191-Dum-E-so100-fries (old) | apache-2.0 | 49.6 | 40.7 | 14.1 (loo) | 18.5 |
| hoon-shin/so100_basketball (old) | apache-2.0 | 36.2 | 29.5 | 17.6 (loo) | 12.1 |
| liuhuanjim013/so100_th_1 (old) | apache-2.0 | 56.4 | 48.1 | 19.5 (loo) | 18.0 |
| chanwook/so101_boat_in_basket_20260610_200641 | apache-2.0 | 83.9 | 76.6 | 34.6 (loo) | 22.1 |
| gdut508/final_so100_test_bowl (old) | apache-2.0 | 77.7 | 67.1 | 28.1 (loo) | 21.6 |
| Jeevesh2009/so101_gray_block_lowvar_test (old) | apache-2.0 | 59.8 | 43.4 | 33.0 (loo) | 21.7 |
| khanhnd61/so101-multi-task | apache-2.0 | 534.1 | 522.0 | 521.6 | 141.2 |
| Tacoin/so101_pick_place_50 | apache-2.0 | 48.4 | 42.4 | 19.0 (loo) | 28.0 |
| MsJNeko/so101_prac2 (old) | apache-2.0 | 63.1 | 54.5 | 38.4 (loo) | 31.6 |
| labaruss/so100_cube_to_cup (old) | apache-2.0 | 82.5 | 75.5 | 47.3 (loo) | 40.3 |
| baladhurgesh97/so100_test (old) | apache-2.0 | 86.8 | 79.2 | 45.9 (loo) | 35.5 |
| sixpigs1/so100_stack_cube_error (old) | apache-2.0 | 74.9 | 55.9 | 25.9 (loo) | 7.9 |
| sshh11/so100_orange_50ep_2cam_2 (old) | apache-2.0 | 69.4 | 56.5 | 15.1 (loo) | 14.3 |
| dnn1002/so101_cleanup_table_test_20260725_101717 | apache-2.0 | 42.4 | 38.7 | 18.2 (loo) | 17.8 |
| klvarshaa/so101_barcode_ep_v5 | apache-2.0 | 67.0 | 62.9 | 32.3 (loo) | 34.9 |
| Jiamo0912/so101-cube-drawer | apache-2.0 | 73.3 | 62.7 | 30.0 (loo) | 28.1 |
| pengjunkun/so100_push_to_hole (old) | apache-2.0 | 72.7 | 42.7 | 125.6 (loo) | 41.9 |
| AshBastian9/so101_init_5episodes (old) | apache-2.0 | 61.4 | 58.7 | 35.1 (loo) | 33.4 |
| pandaRQ/so100_test (old) | apache-2.0 | 50.6 | 42.3 | 23.1 (loo) | 15.0 |
| charleyong/so100_tic_tac_toe_updated (old) | apache-2.0 | 70.9 | 55.0 | 34.0 (loo) | 12.6 |
| Bryan304/so101_pickplace_real_01_20261127_162330 | apache-2.0 | 93.9 | 89.3 | 57.4 (loo) | 46.9 |
| masato-ka/so100_cutlery_handling (old) | apache-2.0 | 60.2 | 49.6 | 14.2 | 12.4 |
| RoboColosseum/so101-upright-bottle | apache-2.0 | 124.9 | 113.3 | 71.0 | 64.8 |
| median (60) | | 62.8 | 56.2 | 29.1 | 23.2 |

- stock beats no model on 58 of 60
- community beats stock on 59 of 60
- own fit beats stock on 56 of 60
- own fit beats community on 40 of 60
- old calibration (36 arms): median none 61.9, stock 52.1, community 27.8, own 23.2; stock beats no model on 36 of 36; community beats stock on 35 of 36; own fit beats stock on 33 of 36; own fit beats community on 27 of 36
- new calibration (24 arms): median none 68.6, stock 64.4, community 31.6, own 25.1; stock beats no model on 22 of 24; community beats stock on 24 of 24; own fit beats stock on 23 of 24; own fit beats community on 13 of 24

## Arm joints, no gripper

| Dataset | License | No model | Stock | Community | Own fit |
|---|---|---|---|---|---|
| Stevenyu8888/so101_3d_grab (old) | apache-2.0 | 39.9 | 31.9 | 13.3 | 181.8 |
| ReubenLim/so101_ball_in_cup (old) | apache-2.0 | 41.4 | 38.4 | 16.6 (loo) | 20.9 |
| StrandsAgents/so101_arm1_fill_trim | apache-2.0 | 79.9 | 63.0 | 31.2 (loo) | 31.2 |
| VoicAndrei/so100_cubes_noaptea_companiilor_2 (old) | apache-2.0 | 88.3 | 73.9 | 38.2 (loo) | 25.5 |
| aaronsu11/so100_lego (old) | apache-2.0 | 36.2 | 29.7 | 9.6 (loo) | 27.5 |
| sergiov2000/test_red_50_episodes (old) | apache-2.0 | 33.7 | 27.3 | 13.0 | 81.1 |
| Odog16/so100_cube_stacking_v1 (old) | apache-2.0 | 44.8 | 34.5 | 15.2 (loo) | 13.4 |
| lerobot/svla_so100_pickplace | apache-2.0 | 38.9 | 31.1 | 6.7 (loo) | 3.9 |
| 00ri/so100_battery (old) | apache-2.0 | 36.4 | 29.2 | 9.2 (loo) | 6.5 |
| dragon-95/so100_sorting (old) | apache-2.0 | 88.0 | 76.0 | 88.9 | 10.2 |
| pranavsaroha/so100_medicine_0602 (old) | apache-2.0 | 49.7 | 44.5 | 20.4 (loo) | 11.8 |
| Loki0929/so100_lan (old) | apache-2.0 | 103.7 | 85.2 | 41.3 (loo) | 20.0 |
| vasco281204/so101-stack-blocks-failure-correction | apache-2.0 | 58.9 | 54.5 | 25.6 | 56.9 |
| cagataydev/so101-tic-tac-toe | apache-2.0 | 47.7 | 39.5 | 5.9 (loo) | 9.2 |
| zsoo0o/so101_color_cup_3task_148eps | apache-2.0 | 121.7 | 104.0 | 46.7 (loo) | 24.2 |
| SalZa2004/so101_stack_cubes_depth | apache-2.0 | 98.2 | 84.1 | 39.6 (loo) | 18.2 |
| jmhf46/so101_push_v2 | apache-2.0 | 42.1 | 36.5 | 8.1 (loo) | 8.5 |
| 356c/so100_nut_test_11 (old) | apache-2.0 | 35.2 | 28.0 | 13.0 (loo) | 9.0 |
| slowturtle99/so100_dataset_2 (old) | apache-2.0 | 66.1 | 52.6 | 6.2 (loo) | 4.6 |
| shreyasgite/so100_base_env (old) | apache-2.0 | 62.9 | 54.0 | 18.0 (loo) | 12.7 |
| SahilChande/so100_pick_carrot (old) | apache-2.0 | 49.2 | 40.2 | 8.2 (loo) | 6.6 |
| danaaubakirova/so100_v2_task_3 (old) | apache-2.0 | 47.2 | 37.6 | 6.3 (loo) | 4.1 |
| WY1007/so101_cylinder_v2_20261126_112009 | apache-2.0 | 47.3 | 114.3 | 30.6 (loo) | 33.8 |
| dobri420/pick-cube-so101 | apache-2.0 | 106.6 | 93.8 | 27.2 (loo) | 26.7 |
| boyangs235/so100-Put_square_into_area (old) | apache-2.0 | 40.5 | 33.3 | 13.6 (loo) | 17.3 |
| jiuyal2/so100_marker (old) | apache-2.0 | 59.0 | 47.4 | 13.7 (loo) | 19.4 |
| geonmin-kim/SO101-lv4-3color-cube-mat-to-mat-no-human-reset-v1 | apache-2.0 | 74.2 | 62.5 | 8.9 (loo) | 6.4 |
| maximilienroberti/so100_lego_red_box (old) | apache-2.0 | 93.2 | 79.1 | 58.4 (loo) | 12.9 |
| nevertmr/so101_coffee_rollouts | apache-2.0 | 192.7 | 112.6 | 48.8 (loo) | 16.0 |
| SharkDan/so100_test_f1 (old) | apache-2.0 | 29.0 | 23.3 | 10.3 (loo) | 6.8 |
| Sah1lMane/so101_pick_three | apache-2.0 | 52.6 | 44.8 | 6.2 (loo) | 4.9 |
| bjb7/so101_berm_build_test_1 (old) | apache-2.0 | 84.9 | 75.6 | 36.5 (loo) | 25.7 |
| nikodembartnik/so101_pencil_holder_2 | apache-2.0 | 60.7 | 52.6 | 5.4 (loo) | 4.6 |
| apayan/so100_ball8 (old) | apache-2.0 | 31.0 | 26.5 | 9.9 | 55.4 |
| Akhila2895/so101_ball_cup_20261206_163240 | apache-2.0 | 58.7 | 50.4 | 13.5 (loo) | 13.4 |
| Deviant65/so101_redcube_3new | apache-2.0 | 41.1 | 35.4 | 17.4 (loo) | 21.3 |
| dmowns/so101_pick_place_items | apache-2.0 | 55.2 | 76.9 | 26.6 (loo) | 14.0 |
| LeRobot-worldwide-hackathon/191-Dum-E-so100-fries (old) | apache-2.0 | 46.7 | 37.1 | 7.7 (loo) | 4.4 |
| hoon-shin/so100_basketball (old) | apache-2.0 | 36.9 | 29.9 | 10.4 (loo) | 8.5 |
| liuhuanjim013/so100_th_1 (old) | apache-2.0 | 57.0 | 47.4 | 11.2 (loo) | 9.5 |
| chanwook/so101_boat_in_basket_20260610_200641 | apache-2.0 | 86.9 | 79.1 | 34.6 (loo) | 19.1 |
| gdut508/final_so100_test_bowl (old) | apache-2.0 | 78.2 | 67.0 | 22.7 (loo) | 11.9 |
| Jeevesh2009/so101_gray_block_lowvar_test (old) | apache-2.0 | 62.8 | 44.4 | 33.7 (loo) | 21.8 |
| khanhnd61/so101-multi-task | apache-2.0 | 584.7 | 571.6 | 571.3 | 154.7 |
| Tacoin/so101_pick_place_50 | apache-2.0 | 44.1 | 36.6 | 4.5 (loo) | 22.6 |
| MsJNeko/so101_prac2 (old) | apache-2.0 | 55.4 | 44.1 | 29.2 (loo) | 20.1 |
| labaruss/so100_cube_to_cup (old) | apache-2.0 | 67.1 | 57.3 | 19.3 (loo) | 12.1 |
| baladhurgesh97/so100_test (old) | apache-2.0 | 82.9 | 74.5 | 38.5 (loo) | 20.9 |
| sixpigs1/so100_stack_cube_error (old) | apache-2.0 | 54.5 | 42.2 | 11.9 (loo) | 8.5 |
| sshh11/so100_orange_50ep_2cam_2 (old) | apache-2.0 | 70.0 | 56.4 | 12.0 (loo) | 12.0 |
| dnn1002/so101_cleanup_table_test_20260725_101717 | apache-2.0 | 35.8 | 32.6 | 5.4 (loo) | 4.8 |
| klvarshaa/so101_barcode_ep_v5 | apache-2.0 | 57.4 | 52.8 | 8.4 (loo) | 9.2 |
| Jiamo0912/so101-cube-drawer | apache-2.0 | 71.6 | 59.5 | 19.0 (loo) | 8.1 |
| pengjunkun/so100_push_to_hole (old) | apache-2.0 | 79.0 | 46.0 | 137.3 (loo) | 45.2 |
| AshBastian9/so101_init_5episodes (old) | apache-2.0 | 46.9 | 44.3 | 13.1 (loo) | 11.8 |
| pandaRQ/so100_test (old) | apache-2.0 | 48.1 | 41.1 | 15.0 (loo) | 15.5 |
| charleyong/so100_tic_tac_toe_updated (old) | apache-2.0 | 75.8 | 58.2 | 34.2 (loo) | 9.1 |
| Bryan304/so101_pickplace_real_01_20261127_162330 | apache-2.0 | 66.0 | 62.1 | 25.4 (loo) | 11.5 |
| masato-ka/so100_cutlery_handling (old) | apache-2.0 | 63.2 | 52.0 | 9.4 | 10.2 |
| RoboColosseum/so101-upright-bottle | apache-2.0 | 89.0 | 74.1 | 12.6 | 18.1 |
| median (60) | | 58.0 | 48.9 | 14.4 | 13.2 |

- stock beats no model on 58 of 60
- community beats stock on 58 of 60
- own fit beats stock on 56 of 60
- own fit beats community on 43 of 60
- old calibration (36 arms): median none 54.9, stock 44.3, community 13.7, own 12.4; stock beats no model on 36 of 36; community beats stock on 34 of 36; own fit beats stock on 33 of 36; own fit beats community on 27 of 36
- new calibration (24 arms): median none 59.8, stock 60.8, community 18.2, own 15.0; stock beats no model on 22 of 24; community beats stock on 24 of 24; own fit beats stock on 23 of 24; own fit beats community on 16 of 24

## Command

```sh
cd python
python ../benchmark/public_arms.py --model path/to/SO-ARM100/Simulation/SO101/so101_new_calib.xml --fits fits --arms 60 --scan 300 --report ../benchmark/results/public_arms.md
```
