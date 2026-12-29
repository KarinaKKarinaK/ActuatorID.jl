# SO-100 or SO-101 only community entries vs library:sts3215-community

Script: benchmark/so100_library.py. Arms: the source list of library:sts3215-community with a stored plain fit in benchmark/results/public_arms_fits (52 of 52). Held-out error, mrad RMS over the six joints, on episode 3 of each dataset (never fitted). community: median of the other arms' fits (leave-one-out). same type: median of the other arms' fits of the same robot_type. stock: benchmark/public_arms.py's stock SO-101 MuJoCo model column (results/public_arms.md).

## SO-100 arms (27)

| Dataset | No model | Stock | community | same type |
|---|---|---|---|---|
| VoicAndrei/so100_cubes_noaptea_companiilor_2 | 86.2 | 72.8 | 37.2 | 32.3 |
| aaronsu11/so100_lego | 37.5 | 30.7 | 13.0 | 10.5 |
| Odog16/so100_cube_stacking_v1 | 42.6 | 33.3 | 18.8 | 15.4 |
| lerobot/svla_so100_pickplace | 42.8 | 36.7 | 20.0 | 19.9 |
| 00ri/so100_battery | 36.4 | 29.7 | 13.2 | 11.4 |
| pranavsaroha/so100_medicine_0602 | 52.4 | 47.7 | 27.1 | 27.8 |
| Loki0929/so100_lan | 103.5 | 82.3 | 43.9 | 46.0 |
| 356c/so100_nut_test_11 | 47.6 | 43.0 | 33.2 | 33.4 |
| slowturtle99/so100_dataset_2 | 73.2 | 61.3 | 27.4 | 28.5 |
| shreyasgite/so100_base_env | 64.6 | 56.6 | 25.1 | 28.1 |
| SahilChande/so100_pick_carrot | 52.6 | 45.0 | 21.9 | 21.6 |
| danaaubakirova/so100_v2_task_3 | 66.4 | 60.6 | 43.5 | 44.3 |
| boyangs235/so100-Put_square_into_area | 62.4 | 58.4 | 45.0 | 46.5 |
| jiuyal2/so100_marker | 59.7 | 49.2 | 20.2 | 23.7 |
| maximilienroberti/so100_lego_red_box | 89.1 | 76.3 | 55.4 | 28.7 |
| SharkDan/so100_test_f1 | 27.5 | 22.3 | 12.8 | 10.1 |
| LeRobot-worldwide-hackathon/191-Dum-E-so100-fries | 49.6 | 40.7 | 14.1 | 13.6 |
| hoon-shin/so100_basketball | 36.2 | 29.5 | 17.6 | 15.8 |
| liuhuanjim013/so100_th_1 | 56.4 | 48.1 | 19.5 | 19.3 |
| gdut508/final_so100_test_bowl | 77.7 | 67.1 | 28.1 | 31.4 |
| labaruss/so100_cube_to_cup | 82.5 | 75.5 | 47.3 | 50.3 |
| baladhurgesh97/so100_test | 86.8 | 79.2 | 45.9 | 49.1 |
| sixpigs1/so100_stack_cube_error | 74.9 | 55.9 | 25.9 | 16.6 |
| sshh11/so100_orange_50ep_2cam_2 | 69.4 | 56.5 | 15.1 | 16.0 |
| pengjunkun/so100_push_to_hole | 72.7 | 42.7 | 125.6 | 106.3 |
| pandaRQ/so100_test | 50.6 | 42.3 | 23.1 | 20.7 |
| charleyong/so100_tic_tac_toe_updated | 70.9 | 55.0 | 34.0 | 22.8 |
| median | 62.4 | 49.2 | 25.9 | 23.7 |

- same type beats community on 15 of 27; median difference -0.20 mrad

## SO-101 arms (25)

| Dataset | No model | Stock | community | same type |
|---|---|---|---|---|
| ReubenLim/so101_ball_in_cup | 40.7 | 37.2 | 18.1 | 18.0 |
| StrandsAgents/so101_arm1_fill_trim | 84.0 | 69.7 | 38.5 | 36.8 |
| cagataydev/so101-tic-tac-toe | 48.0 | 40.9 | 13.2 | 14.4 |
| zsoo0o/so101_color_cup_3task_148eps | 113.2 | 96.7 | 44.3 | 36.1 |
| SalZa2004/so101_stack_cubes_depth | 102.2 | 89.3 | 50.4 | 44.2 |
| jmhf46/so101_push_v2 | 38.5 | 33.4 | 7.5 | 6.6 |
| WY1007/so101_cylinder_v2_20261126_112009 | 54.0 | 109.1 | 37.4 | 37.8 |
| dobri420/pick-cube-so101 | 109.2 | 97.7 | 42.7 | 46.0 |
| geonmin-kim/SO101-lv4-3color-cube-mat-to-mat-no-human-reset-v1 | 74.1 | 63.5 | 18.9 | 21.0 |
| nevertmr/so101_coffee_rollouts | 178.9 | 105.3 | 44.8 | 39.9 |
| Sah1lMane/so101_pick_three | 52.4 | 44.8 | 12.5 | 14.3 |
| bjb7/so101_berm_build_test_1 | 79.1 | 70.8 | 35.5 | 34.0 |
| nikodembartnik/so101_pencil_holder_2 | 59.7 | 52.0 | 10.8 | 14.1 |
| Akhila2895/so101_ball_cup_20261206_163240 | 59.5 | 52.1 | 21.3 | 20.8 |
| Deviant65/so101_redcube_3new | 51.4 | 46.8 | 30.9 | 31.2 |
| dmowns/so101_pick_place_items | 54.5 | 73.0 | 27.7 | 26.4 |
| chanwook/so101_boat_in_basket_20260610_200641 | 83.9 | 76.6 | 34.6 | 32.8 |
| Jeevesh2009/so101_gray_block_lowvar_test | 59.8 | 43.4 | 33.0 | 32.1 |
| Tacoin/so101_pick_place_50 | 48.4 | 42.4 | 19.0 | 20.0 |
| MsJNeko/so101_prac2 | 63.1 | 54.5 | 38.4 | 38.8 |
| dnn1002/so101_cleanup_table_test_20260725_101717 | 42.4 | 38.7 | 18.2 | 19.3 |
| klvarshaa/so101_barcode_ep_v5 | 67.0 | 62.9 | 32.3 | 32.0 |
| Jiamo0912/so101-cube-drawer | 73.3 | 62.7 | 30.0 | 37.8 |
| AshBastian9/so101_init_5episodes | 61.4 | 58.7 | 35.1 | 34.4 |
| Bryan304/so101_pickplace_real_01_20261127_162330 | 93.9 | 89.3 | 57.4 | 53.3 |
| median | 61.4 | 62.7 | 32.3 | 32.1 |

- same type beats community on 14 of 25; median difference -0.39 mrad

## Command

```sh
cd python
python ../benchmark/so100_library.py --report ../benchmark/results/so100_library.md
```
