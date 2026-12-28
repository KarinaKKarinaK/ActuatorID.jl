# Hub (teleop) fits: start at the community values with a prior toward them (2026-12-29)

Held-out error, mrad RMS over all six joints, episode 3 of each of the 60 arms of public_arms.md (episodes 0 to 2 fitted).
Plain: the stored fit (`actuatorid calibrate`, neutral start, no prior). Community: library:sts3215-community, or for an arm
in its source list (loo) the median of the other source arms' fits; that same entry is the start and the prior target, so
no arm sees its own fit. Start: community start, no prior. Prior: the weight (0, 0.001, 0.003, 0.01, 0.03 rad) that scored
best on episode 2 when episodes 0 and 1 were fitted, then refitted on 0 to 2. Episode 3 never picks anything.

| | Plain | Community | Start | Prior |
|---|---|---|---|---|
| median (60) | 23.2 | 29.1 | 21.7 | 21.6 |

- prior beats plain on 43 of 60, community on 52 of 60; plain beats community on 40 of 60
- start alone beats plain on 43 of 60, community on 49 of 60; prior beats start on 24 of 60: most of the gain is the start
- weights chosen: 0.0 on 13, 0.001 on 21, 0.003 on 10, 0.01 on 8, 0.03 on 8
- cagataydev/so101-tic-tac-toe: plain 18.1, community (loo) 13.2, prior 13.2 (weight 0.03)

Adopted: `calibrate`, `passport` and `drift` with --hf-dataset (Feetech arms, no --start) do this; --record and logs are unchanged.
It adds five short fits, about 50 s on 3 threads.

| Dataset | Plain | Community | Start | Prior | Weight |
|---|---|---|---|---|---|
| Stevenyu8888/so101_3d_grab | 167.9 | 28.2 | 25.5 | 25.5 | 0.0 |
| ReubenLim/so101_ball_in_cup (loo) | 19.7 | 18.1 | 9.4 | 9.4 | 0.001 |
| StrandsAgents/so101_arm1_fill_trim (loo) | 39.6 | 38.5 | 38.6 | 38.4 | 0.001 |
| VoicAndrei/so100_cubes_noaptea_companiilor_2 (loo) | 26.6 | 37.2 | 21.7 | 21.7 | 0.001 |
| aaronsu11/so100_lego (loo) | 25.7 | 13.0 | 7.7 | 7.7 | 0.0 |
| sergiov2000/test_red_50_episodes | 76.4 | 22.3 | 20.0 | 20.0 | 0.0 |
| Odog16/so100_cube_stacking_v1 (loo) | 15.4 | 18.8 | 13.3 | 13.0 | 0.001 |
| lerobot/svla_so100_pickplace (loo) | 19.5 | 20.0 | 19.1 | 19.2 | 0.001 |
| 00ri/so100_battery (loo) | 13.2 | 13.2 | 10.4 | 9.9 | 0.001 |
| dragon-95/so100_sorting | 87.0 | 124.6 | 87.1 | 87.1 | 0.0 |
| pranavsaroha/so100_medicine_0602 (loo) | 22.6 | 27.1 | 22.3 | 22.8 | 0.001 |
| Loki0929/so100_lan (loo) | 22.3 | 43.9 | 21.2 | 21.2 | 0.0 |
| vasco281204/so101-stack-blocks-failure-correction | 71.4 | 40.4 | 68.0 | 75.1 | 0.03 |
| cagataydev/so101-tic-tac-toe (loo) | 18.1 | 13.2 | 19.6 | 13.2 | 0.03 |
| zsoo0o/so101_color_cup_3task_148eps (loo) | 22.1 | 44.3 | 21.9 | 21.7 | 0.001 |
| SalZa2004/so101_stack_cubes_depth (loo) | 34.1 | 50.4 | 33.2 | 34.3 | 0.003 |
| jmhf46/so101_push_v2 (loo) | 7.8 | 7.5 | 7.6 | 6.8 | 0.01 |
| 356c/so100_nut_test_11 (loo) | 37.0 | 33.2 | 35.6 | 30.6 | 0.003 |
| slowturtle99/so100_dataset_2 (loo) | 26.7 | 27.4 | 26.8 | 26.8 | 0.0 |
| shreyasgite/so100_base_env (loo) | 20.6 | 25.1 | 20.7 | 20.7 | 0.0 |
| SahilChande/so100_pick_carrot (loo) | 25.4 | 21.9 | 20.6 | 21.0 | 0.03 |
| danaaubakirova/so100_v2_task_3 (loo) | 37.3 | 43.5 | 36.5 | 40.1 | 0.001 |
| WY1007/so101_cylinder_v2_20261126_112009 (loo) | 41.9 | 37.4 | 40.8 | 40.8 | 0.0 |
| dobri420/pick-cube-so101 (loo) | 42.9 | 42.7 | 48.0 | 46.4 | 0.003 |
| boyangs235/so100-Put_square_into_area (loo) | 42.1 | 45.0 | 41.3 | 42.2 | 0.003 |
| jiuyal2/so100_marker (loo) | 24.9 | 20.2 | 25.1 | 25.1 | 0.0 |
| geonmin-kim/SO101-lv4-3color-cube-mat-to-mat-no-human-reset-v1 (loo) | 17.2 | 18.9 | 17.4 | 18.3 | 0.01 |
| maximilienroberti/so100_lego_red_box (loo) | 22.9 | 55.4 | 22.1 | 18.1 | 0.003 |
| nevertmr/so101_coffee_rollouts (loo) | 15.1 | 44.8 | 14.6 | 14.6 | 0.001 |
| SharkDan/so100_test_f1 (loo) | 10.5 | 12.8 | 10.5 | 8.9 | 0.01 |
| Sah1lMane/so101_pick_three (loo) | 11.4 | 12.5 | 11.4 | 10.9 | 0.003 |
| bjb7/so101_berm_build_test_1 (loo) | 23.5 | 35.5 | 23.4 | 23.4 | 0.0 |
| nikodembartnik/so101_pencil_holder_2 (loo) | 11.4 | 10.8 | 10.0 | 10.4 | 0.01 |
| apayan/so100_ball8 | 70.2 | 52.4 | 48.3 | 45.8 | 0.03 |
| Akhila2895/so101_ball_cup_20261206_163240 (loo) | 22.1 | 21.3 | 21.0 | 21.8 | 0.001 |
| Deviant65/so101_redcube_3new (loo) | 34.6 | 30.9 | 31.9 | 31.4 | 0.001 |
| dmowns/so101_pick_place_items (loo) | 18.5 | 27.7 | 18.8 | 19.0 | 0.003 |
| LeRobot-worldwide-hackathon/191-Dum-E-so100-fries (loo) | 18.5 | 14.1 | 25.6 | 12.2 | 0.003 |
| hoon-shin/so100_basketball (loo) | 12.1 | 17.6 | 11.9 | 11.9 | 0.0 |
| liuhuanjim013/so100_th_1 (loo) | 18.0 | 19.5 | 18.0 | 17.8 | 0.001 |
| chanwook/so101_boat_in_basket_20260610_200641 (loo) | 22.1 | 34.6 | 21.5 | 21.6 | 0.001 |
| gdut508/final_so100_test_bowl (loo) | 21.6 | 28.1 | 21.6 | 21.6 | 0.0 |
| Jeevesh2009/so101_gray_block_lowvar_test (loo) | 21.7 | 33.0 | 21.6 | 21.6 | 0.001 |
| khanhnd61/so101-multi-task | 141.2 | 521.6 | 144.6 | 122.9 | 0.01 |
| Tacoin/so101_pick_place_50 (loo) | 28.0 | 19.0 | 56.7 | 20.7 | 0.03 |
| MsJNeko/so101_prac2 (loo) | 31.6 | 38.4 | 31.0 | 32.0 | 0.001 |
| labaruss/so100_cube_to_cup (loo) | 40.3 | 47.3 | 40.4 | 45.2 | 0.03 |
| baladhurgesh97/so100_test (loo) | 35.5 | 45.9 | 36.2 | 31.8 | 0.01 |
| sixpigs1/so100_stack_cube_error (loo) | 7.9 | 25.9 | 11.0 | 7.7 | 0.001 |
| sshh11/so100_orange_50ep_2cam_2 (loo) | 14.3 | 15.1 | 13.3 | 13.6 | 0.003 |
| dnn1002/so101_cleanup_table_test_20260725_101717 (loo) | 17.8 | 18.2 | 17.7 | 17.7 | 0.001 |
| klvarshaa/so101_barcode_ep_v5 (loo) | 34.9 | 32.3 | 32.0 | 31.3 | 0.03 |
| Jiamo0912/so101-cube-drawer (loo) | 28.1 | 30.0 | 19.2 | 18.9 | 0.001 |
| pengjunkun/so100_push_to_hole (loo) | 41.9 | 125.6 | 28.2 | 31.8 | 0.001 |
| AshBastian9/so101_init_5episodes (loo) | 33.4 | 35.1 | 33.7 | 33.3 | 0.001 |
| pandaRQ/so100_test (loo) | 15.0 | 23.1 | 13.6 | 15.4 | 0.01 |
| charleyong/so100_tic_tac_toe_updated (loo) | 12.6 | 34.0 | 12.8 | 18.9 | 0.03 |
| Bryan304/so101_pickplace_real_01_20261127_162330 (loo) | 46.9 | 57.4 | 46.9 | 46.9 | 0.0 |
| masato-ka/so100_cutlery_handling | 12.4 | 14.2 | 12.1 | 12.2 | 0.01 |
| RoboColosseum/so101-upright-bottle | 64.8 | 71.0 | 63.9 | 64.0 | 0.003 |

```sh
cd python && python ../benchmark/teleop_prior.py --out rows.jsonl
```
