# Public SO-100/SO-101 arms: stock model, community entry, own fit (2026-12-23)

Held-out error, mrad RMS, on episode 3 of each dataset (episodes 0 to 2 fitted), 58 arms, one per Hub user. Stock: so101_new_calib.xml replayed in MuJoCo 4.2.0. Community: library:sts3215-community; rows marked loo are arms in its source list, scored with the median of the other source arms' fits. Rows marked old (35 arms) were recorded with LeRobot before 0.2's calibration and are mapped to the model's zeros (actuatorid.convention).

Checked 120 datasets with a permissive license, one per Hub user. Left out: 63 another dataset of the same Hub user, 56 outside the model's joint ranges, 2 fit failed.

## All six joints

| Dataset | License | No model | Stock | Community | Own fit |
|---|---|---|---|---|---|
| Stevenyu8888/so101_3d_grab (old) | apache-2.0 | 49.3 | 42.9 | 31.5 (loo) | 167.9 |
| ReubenLim/so101_ball_in_cup (old) | apache-2.0 | 40.7 | 37.2 | 29.4 (loo) | 19.7 |
| StrandsAgents/so101_arm1_fill_trim | apache-2.0 | 84.0 | 69.7 | 44.8 (loo) | 39.6 |
| VoicAndrei/so100_cubes_noaptea_companiilor_2 (old) | apache-2.0 | 86.2 | 72.8 | 37.1 (loo) | 26.6 |
| aaronsu11/so100_lego (old) | apache-2.0 | 37.5 | 30.7 | 19.2 (loo) | 25.7 |
| sergiov2000/test_red_50_episodes (old) | apache-2.0 | 39.6 | 34.7 | 20.9 (loo) | 76.4 |
| Odog16/so100_cube_stacking_v1 (old) | apache-2.0 | 42.6 | 33.3 | 19.2 (loo) | 15.4 |
| lerobot/svla_so100_pickplace | apache-2.0 | 42.8 | 36.7 | 21.9 | 19.5 |
| 00ri/so100_battery (old) | apache-2.0 | 36.4 | 29.7 | 17.4 | 13.2 |
| dragon-95/so100_sorting (old) | apache-2.0 | 132.5 | 125.3 | 102.8 | 87.0 |
| pranavsaroha/so100_medicine_0602 (old) | apache-2.0 | 52.4 | 47.7 | 36.7 | 22.6 |
| Loki0929/so100_lan (old) | apache-2.0 | 103.5 | 82.3 | 35.1 | 22.3 |
| vasco281204/so101-stack-blocks-failure-correction | apache-2.0 | 70.2 | 65.3 | 51.8 | 71.4 |
| cagataydev/so101-tic-tac-toe | apache-2.0 | 48.0 | 40.9 | 21.2 | 18.1 |
| zsoo0o/so101_color_cup_3task_148eps | apache-2.0 | 113.2 | 96.7 | 53.1 | 22.1 |
| SalZa2004/so101_stack_cubes_depth | apache-2.0 | 102.2 | 89.3 | 58.1 | 34.1 |
| jmhf46/so101_push_v2 | apache-2.0 | 38.5 | 33.4 | 20.3 | 7.8 |
| 356c/so100_nut_test_11 (old) | apache-2.0 | 47.6 | 43.0 | 34.0 | 37.0 |
| slowturtle99/so100_dataset_2 (old) | apache-2.0 | 73.2 | 61.3 | 31.0 | 26.7 |
| shreyasgite/so100_base_env (old) | apache-2.0 | 64.6 | 56.6 | 34.4 | 20.6 |
| SahilChande/so100_pick_carrot (old) | apache-2.0 | 52.6 | 45.0 | 27.0 | 25.4 |
| danaaubakirova/so100_v2_task_3 (old) | apache-2.0 | 66.4 | 60.6 | 44.1 | 37.3 |
| WY1007/so101_cylinder_v2_20261126_112009 | apache-2.0 | 54.0 | 109.1 | 38.6 | 41.9 |
| dobri420/pick-cube-so101 | apache-2.0 | 109.2 | 97.7 | 56.7 | 42.9 |
| boyangs235/so100-Put_square_into_area (old) | apache-2.0 | 62.4 | 58.4 | 45.2 | 42.1 |
| jiuyal2/so100_marker (old) | apache-2.0 | 59.7 | 49.2 | 23.2 | 24.9 |
| geonmin-kim/SO101-lv4-3color-cube-mat-to-mat-no-human-reset-v1 | apache-2.0 | 74.1 | 63.5 | 24.5 | 17.2 |
| maximilienroberti/so100_lego_red_box (old) | apache-2.0 | 89.1 | 76.3 | 40.2 | 22.9 |
| nevertmr/so101_coffee_rollouts | apache-2.0 | 178.9 | 105.3 | 48.1 | 15.1 |
| SharkDan/so100_test_f1 (old) | apache-2.0 | 27.5 | 22.3 | 16.1 | 10.5 |
| Sah1lMane/so101_pick_three | apache-2.0 | 52.4 | 44.8 | 25.6 | 11.4 |
| bjb7/so101_berm_build_test_1 (old) | apache-2.0 | 79.1 | 70.8 | 51.3 | 23.5 |
| nikodembartnik/so101_pencil_holder_2 | apache-2.0 | 59.7 | 52.0 | 18.1 | 11.4 |
| apayan/so100_ball8 (old) | apache-2.0 | 65.4 | 63.1 | 52.6 | 70.2 |
| Akhila2895/so101_ball_cup_20261206_163240 | apache-2.0 | 59.5 | 52.1 | 26.0 | 22.1 |
| Deviant65/so101_redcube_3new | apache-2.0 | 51.4 | 46.8 | 33.1 | 34.6 |
| dmowns/so101_pick_place_items | apache-2.0 | 54.5 | 73.0 | 36.4 | 18.5 |
| LeRobot-worldwide-hackathon/191-Dum-E-so100-fries (old) | apache-2.0 | 49.6 | 40.7 | 18.7 | 18.5 |
| hoon-shin/so100_basketball (old) | apache-2.0 | 36.2 | 29.5 | 21.4 | 12.1 |
| liuhuanjim013/so100_th_1 (old) | apache-2.0 | 56.4 | 48.1 | 22.5 | 18.0 |
| chanwook/so101_boat_in_basket_20260610_200641 | apache-2.0 | 83.9 | 76.6 | 51.4 | 22.1 |
| gdut508/final_so100_test_bowl (old) | apache-2.0 | 77.7 | 67.1 | 40.0 | 21.6 |
| Jeevesh2009/so101_gray_block_lowvar_test (old) | apache-2.0 | 59.8 | 43.4 | 41.7 | 21.7 |
| khanhnd61/so101-multi-task | apache-2.0 | 534.1 | 522.0 | 521.3 | 141.2 |
| Tacoin/so101_pick_place_50 | apache-2.0 | 48.4 | 42.4 | 24.6 | 28.0 |
| MsJNeko/so101_prac2 (old) | apache-2.0 | 63.1 | 54.5 | 38.5 | 31.6 |
| labaruss/so100_cube_to_cup (old) | apache-2.0 | 82.5 | 75.5 | 51.2 | 40.3 |
| baladhurgesh97/so100_test (old) | apache-2.0 | 86.8 | 79.2 | 58.1 | 35.5 |
| sixpigs1/so100_stack_cube_error (old) | apache-2.0 | 74.9 | 55.9 | 33.7 | 7.9 |
| sshh11/so100_orange_50ep_2cam_2 (old) | apache-2.0 | 69.4 | 56.5 | 23.4 | 14.3 |
| dnn1002/so101_cleanup_table_test_20260725_101717 | apache-2.0 | 42.4 | 38.7 | 24.0 | 17.8 |
| klvarshaa/so101_barcode_ep_v5 | apache-2.0 | 67.0 | 62.9 | 35.0 | 34.9 |
| Jiamo0912/so101-cube-drawer | apache-2.0 | 73.3 | 62.7 | 33.1 | 28.1 |
| pengjunkun/so100_push_to_hole (old) | apache-2.0 | 72.7 | 42.7 | 99.8 | 41.9 |
| AshBastian9/so101_init_5episodes (old) | apache-2.0 | 61.4 | 58.7 | 39.8 | 33.4 |
| pandaRQ/so100_test (old) | apache-2.0 | 50.6 | 42.3 | 32.6 | 15.0 |
| charleyong/so100_tic_tac_toe_updated (old) | apache-2.0 | 70.9 | 55.0 | 36.2 | 12.6 |
| Bryan304/so101_pickplace_real_01_20261127_162330 | apache-2.0 | 93.9 | 89.3 | 61.4 | 46.9 |
| median (58) | | 62.8 | 56.2 | 34.7 | 23.2 |

- stock beats no model on 56 of 58
- community beats stock on 57 of 58
- own fit beats stock on 54 of 58
- own fit beats community on 48 of 58
- old calibration (35 arms): median none 62.4, stock 54.5, community 34.4, own 23.5; stock beats no model on 35 of 35; community beats stock on 34 of 35; own fit beats stock on 32 of 35; own fit beats community on 29 of 35
- new calibration (23 arms): median none 67.0, stock 63.5, community 35.0, own 22.1; stock beats no model on 21 of 23; community beats stock on 23 of 23; own fit beats stock on 22 of 23; own fit beats community on 19 of 23

## Arm joints, no gripper

| Dataset | License | No model | Stock | Community | Own fit |
|---|---|---|---|---|---|
| Stevenyu8888/so101_3d_grab (old) | apache-2.0 | 39.9 | 31.9 | 20.2 (loo) | 181.8 |
| ReubenLim/so101_ball_in_cup (old) | apache-2.0 | 41.4 | 38.4 | 30.1 (loo) | 20.9 |
| StrandsAgents/so101_arm1_fill_trim | apache-2.0 | 79.9 | 63.0 | 40.9 (loo) | 31.2 |
| VoicAndrei/so100_cubes_noaptea_companiilor_2 (old) | apache-2.0 | 88.3 | 73.9 | 37.8 (loo) | 25.5 |
| aaronsu11/so100_lego (old) | apache-2.0 | 36.2 | 29.7 | 16.8 (loo) | 27.5 |
| sergiov2000/test_red_50_episodes (old) | apache-2.0 | 33.7 | 27.3 | 11.0 (loo) | 81.1 |
| Odog16/so100_cube_stacking_v1 (old) | apache-2.0 | 44.8 | 34.5 | 14.5 (loo) | 13.4 |
| lerobot/svla_so100_pickplace | apache-2.0 | 38.9 | 31.1 | 11.9 | 3.9 |
| 00ri/so100_battery (old) | apache-2.0 | 36.4 | 29.2 | 14.5 | 6.6 |
| dragon-95/so100_sorting (old) | apache-2.0 | 88.0 | 76.0 | 45.9 | 10.2 |
| pranavsaroha/so100_medicine_0602 (old) | apache-2.0 | 49.7 | 44.5 | 33.8 | 11.8 |
| Loki0929/so100_lan (old) | apache-2.0 | 103.7 | 85.2 | 26.6 | 20.0 |
| vasco281204/so101-stack-blocks-failure-correction | apache-2.0 | 58.9 | 54.5 | 43.5 | 56.9 |
| cagataydev/so101-tic-tac-toe | apache-2.0 | 47.7 | 39.5 | 18.4 | 9.2 |
| zsoo0o/so101_color_cup_3task_148eps | apache-2.0 | 121.7 | 104.0 | 56.1 | 24.2 |
| SalZa2004/so101_stack_cubes_depth | apache-2.0 | 98.2 | 84.1 | 52.0 | 18.2 |
| jmhf46/so101_push_v2 | apache-2.0 | 42.1 | 36.5 | 22.2 | 8.5 |
| 356c/so100_nut_test_11 (old) | apache-2.0 | 35.2 | 28.0 | 16.2 | 9.0 |
| slowturtle99/so100_dataset_2 (old) | apache-2.0 | 66.1 | 52.6 | 17.8 | 4.6 |
| shreyasgite/so100_base_env (old) | apache-2.0 | 62.9 | 54.0 | 31.8 | 12.7 |
| SahilChande/so100_pick_carrot (old) | apache-2.0 | 49.2 | 40.2 | 19.4 | 6.6 |
| danaaubakirova/so100_v2_task_3 (old) | apache-2.0 | 47.2 | 37.6 | 14.0 | 4.1 |
| WY1007/so101_cylinder_v2_20261126_112009 | apache-2.0 | 47.3 | 114.3 | 32.7 | 33.8 |
| dobri420/pick-cube-so101 | apache-2.0 | 106.6 | 93.8 | 49.7 | 26.7 |
| boyangs235/so100-Put_square_into_area (old) | apache-2.0 | 40.5 | 33.3 | 17.6 | 17.3 |
| jiuyal2/so100_marker (old) | apache-2.0 | 59.0 | 47.4 | 18.2 | 19.4 |
| geonmin-kim/SO101-lv4-3color-cube-mat-to-mat-no-human-reset-v1 | apache-2.0 | 74.2 | 62.5 | 19.7 | 6.4 |
| maximilienroberti/so100_lego_red_box (old) | apache-2.0 | 93.2 | 79.1 | 40.7 | 12.9 |
| nevertmr/so101_coffee_rollouts | apache-2.0 | 192.7 | 112.6 | 52.2 | 16.0 |
| SharkDan/so100_test_f1 (old) | apache-2.0 | 29.0 | 23.3 | 13.5 | 6.8 |
| Sah1lMane/so101_pick_three | apache-2.0 | 52.6 | 44.8 | 24.4 | 4.9 |
| bjb7/so101_berm_build_test_1 (old) | apache-2.0 | 84.9 | 75.6 | 54.8 | 25.7 |
| nikodembartnik/so101_pencil_holder_2 | apache-2.0 | 60.7 | 52.6 | 16.7 | 4.6 |
| apayan/so100_ball8 (old) | apache-2.0 | 31.0 | 26.5 | 16.0 | 55.4 |
| Akhila2895/so101_ball_cup_20261206_163240 | apache-2.0 | 58.7 | 50.4 | 20.6 | 13.4 |
| Deviant65/so101_redcube_3new | apache-2.0 | 41.1 | 35.4 | 22.3 | 21.3 |
| dmowns/so101_pick_place_items | apache-2.0 | 55.2 | 76.9 | 36.9 | 14.0 |
| LeRobot-worldwide-hackathon/191-Dum-E-so100-fries (old) | apache-2.0 | 46.7 | 37.1 | 15.8 | 4.4 |
| hoon-shin/so100_basketball (old) | apache-2.0 | 36.9 | 29.9 | 16.0 | 8.5 |
| liuhuanjim013/so100_th_1 (old) | apache-2.0 | 57.0 | 47.4 | 15.8 | 9.5 |
| chanwook/so101_boat_in_basket_20260610_200641 | apache-2.0 | 86.9 | 79.1 | 53.9 | 19.1 |
| gdut508/final_so100_test_bowl (old) | apache-2.0 | 78.2 | 67.0 | 38.6 | 11.9 |
| Jeevesh2009/so101_gray_block_lowvar_test (old) | apache-2.0 | 62.8 | 44.4 | 43.2 | 21.8 |
| khanhnd61/so101-multi-task | apache-2.0 | 584.7 | 571.6 | 570.9 | 154.7 |
| Tacoin/so101_pick_place_50 | apache-2.0 | 44.1 | 36.6 | 18.2 | 22.6 |
| MsJNeko/so101_prac2 (old) | apache-2.0 | 55.4 | 44.1 | 30.2 | 20.1 |
| labaruss/so100_cube_to_cup (old) | apache-2.0 | 67.1 | 57.3 | 31.2 | 12.1 |
| baladhurgesh97/so100_test (old) | apache-2.0 | 82.9 | 74.5 | 54.9 | 20.9 |
| sixpigs1/so100_stack_cube_error (old) | apache-2.0 | 54.5 | 42.2 | 15.7 | 8.5 |
| sshh11/so100_orange_50ep_2cam_2 (old) | apache-2.0 | 70.0 | 56.4 | 22.5 | 12.0 |
| dnn1002/so101_cleanup_table_test_20260725_101717 | apache-2.0 | 35.8 | 32.6 | 17.7 | 4.8 |
| klvarshaa/so101_barcode_ep_v5 | apache-2.0 | 57.4 | 52.8 | 18.8 | 9.2 |
| Jiamo0912/so101-cube-drawer | apache-2.0 | 71.6 | 59.5 | 24.3 | 8.1 |
| pengjunkun/so100_push_to_hole (old) | apache-2.0 | 79.0 | 46.0 | 108.7 | 45.2 |
| AshBastian9/so101_init_5episodes (old) | apache-2.0 | 46.9 | 44.3 | 25.3 | 11.8 |
| pandaRQ/so100_test (old) | apache-2.0 | 48.1 | 41.1 | 27.5 | 15.5 |
| charleyong/so100_tic_tac_toe_updated (old) | apache-2.0 | 75.8 | 58.2 | 36.1 | 9.1 |
| Bryan304/so101_pickplace_real_01_20261127_162330 | apache-2.0 | 66.0 | 62.1 | 38.6 | 11.5 |
| median (58) | | 57.2 | 47.4 | 24.3 | 13.2 |

- stock beats no model on 56 of 58
- community beats stock on 57 of 58
- own fit beats stock on 54 of 58
- own fit beats community on 50 of 58
- old calibration (35 arms): median none 54.5, stock 44.3, community 22.5, own 12.7; stock beats no model on 35 of 35; community beats stock on 34 of 35; own fit beats stock on 32 of 35; own fit beats community on 30 of 35
- new calibration (23 arms): median none 58.9, stock 59.5, community 24.4, own 14.0; stock beats no model on 21 of 23; community beats stock on 23 of 23; own fit beats stock on 22 of 23; own fit beats community on 20 of 23

## Command

```sh
cd python
python ../benchmark/public_arms.py --model path/to/SO-ARM100/Simulation/SO101/so101_new_calib.xml --fits fits --arms 60 --scan 300 --report ../benchmark/results/public_arms.md
```
