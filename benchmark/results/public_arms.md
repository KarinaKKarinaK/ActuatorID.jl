# Public SO-100/SO-101 arms: stock model, community entry, own fit (2026-12-22)

Held-out error, mrad RMS, on episode 3 of each dataset (episodes 0 to 2 fitted), 19 arms, one per Hub user. Stock: so101_new_calib.xml replayed in MuJoCo 4.2.0. Community: library:sts3215-community; rows marked loo are arms in its source list, scored with the median of the other source arms' fits.

Checked 104 datasets with a permissive license, one per Hub user. Left out: 84 outside the model's joint ranges, 63 another dataset of the same Hub user, 1 fit failed.

## All six joints

| Dataset | License | No model | Stock | Community | Own fit |
|---|---|---|---|---|---|
| StrandsAgents/so101_arm1_fill_trim | apache-2.0 | 84.0 | 69.7 | 44.8 (loo) | 39.6 |
| lerobot/svla_so100_pickplace | apache-2.0 | 42.8 | 36.7 | 21.9 | 19.6 |
| vasco281204/so101-stack-blocks-failure-correction | apache-2.0 | 70.2 | 65.3 | 51.8 | 71.4 |
| cagataydev/so101-tic-tac-toe | apache-2.0 | 48.0 | 40.9 | 21.2 | 18.1 |
| zsoo0o/so101_color_cup_3task_148eps | apache-2.0 | 113.2 | 96.7 | 53.1 | 22.1 |
| SalZa2004/so101_stack_cubes_depth | apache-2.0 | 102.2 | 89.3 | 58.1 | 34.1 |
| jmhf46/so101_push_v2 | apache-2.0 | 38.5 | 33.4 | 20.3 | 7.8 |
| WY1007/so101_cylinder_v2_20261126_112009 | apache-2.0 | 54.0 | 109.1 | 38.6 | 37.9 |
| dobri420/pick-cube-so101 | apache-2.0 | 109.2 | 97.7 | 56.7 | 42.9 |
| geonmin-kim/SO101-lv4-3color-cube-mat-to-mat-no-human-reset-v1 | apache-2.0 | 74.1 | 63.5 | 24.5 | 17.2 |
| nevertmr/so101_coffee_rollouts | apache-2.0 | 178.9 | 105.3 | 48.1 | 14.4 |
| Sah1lMane/so101_pick_three | apache-2.0 | 52.4 | 44.8 | 25.6 | 11.4 |
| nikodembartnik/so101_pencil_holder_2 | apache-2.0 | 59.7 | 52.0 | 18.1 | 11.4 |
| Akhila2895/so101_ball_cup_20261206_163240 | apache-2.0 | 59.5 | 52.1 | 26.0 | 22.1 |
| Deviant65/so101_redcube_3new | apache-2.0 | 51.4 | 46.8 | 33.1 | 34.5 |
| dmowns/so101_pick_place_items | apache-2.0 | 54.5 | 73.0 | 36.4 | 19.0 |
| chanwook/so101_boat_in_basket_20260610_200641 | apache-2.0 | 83.9 | 76.6 | 51.4 | 22.0 |
| khanhnd61/so101-multi-task | apache-2.0 | 534.1 | 522.0 | 521.3 | 141.2 |
| Tacoin/so101_pick_place_50 | apache-2.0 | 48.4 | 42.4 | 24.6 | 28.0 |
| median (19) | | 59.7 | 65.3 | 36.4 | 22.1 |

- stock beats no model on 17 of 19
- community beats stock on 19 of 19
- own fit beats stock on 18 of 19
- own fit beats community on 16 of 19

## Arm joints, no gripper

| Dataset | License | No model | Stock | Community | Own fit |
|---|---|---|---|---|---|
| StrandsAgents/so101_arm1_fill_trim | apache-2.0 | 79.9 | 63.0 | 40.9 (loo) | 31.2 |
| lerobot/svla_so100_pickplace | apache-2.0 | 38.9 | 31.1 | 11.9 | 3.9 |
| vasco281204/so101-stack-blocks-failure-correction | apache-2.0 | 58.9 | 54.5 | 43.5 | 56.9 |
| cagataydev/so101-tic-tac-toe | apache-2.0 | 47.7 | 39.5 | 18.4 | 9.2 |
| zsoo0o/so101_color_cup_3task_148eps | apache-2.0 | 121.7 | 104.0 | 56.1 | 24.2 |
| SalZa2004/so101_stack_cubes_depth | apache-2.0 | 98.2 | 84.1 | 52.0 | 18.2 |
| jmhf46/so101_push_v2 | apache-2.0 | 42.1 | 36.5 | 22.2 | 8.5 |
| WY1007/so101_cylinder_v2_20261126_112009 | apache-2.0 | 47.3 | 114.3 | 32.7 | 31.9 |
| dobri420/pick-cube-so101 | apache-2.0 | 106.6 | 93.8 | 49.7 | 26.7 |
| geonmin-kim/SO101-lv4-3color-cube-mat-to-mat-no-human-reset-v1 | apache-2.0 | 74.2 | 62.5 | 19.7 | 6.4 |
| nevertmr/so101_coffee_rollouts | apache-2.0 | 192.7 | 112.6 | 52.2 | 15.2 |
| Sah1lMane/so101_pick_three | apache-2.0 | 52.6 | 44.8 | 24.4 | 4.9 |
| nikodembartnik/so101_pencil_holder_2 | apache-2.0 | 60.7 | 52.6 | 16.7 | 4.6 |
| Akhila2895/so101_ball_cup_20261206_163240 | apache-2.0 | 58.7 | 50.4 | 20.6 | 13.4 |
| Deviant65/so101_redcube_3new | apache-2.0 | 41.1 | 35.4 | 22.3 | 21.3 |
| dmowns/so101_pick_place_items | apache-2.0 | 55.2 | 76.9 | 36.9 | 14.8 |
| chanwook/so101_boat_in_basket_20260610_200641 | apache-2.0 | 86.9 | 79.1 | 53.9 | 19.0 |
| khanhnd61/so101-multi-task | apache-2.0 | 584.7 | 571.6 | 570.9 | 154.7 |
| Tacoin/so101_pick_place_50 | apache-2.0 | 44.1 | 36.6 | 18.2 | 22.6 |
| median (19) | | 58.9 | 62.5 | 32.7 | 18.2 |

- stock beats no model on 17 of 19
- community beats stock on 19 of 19
- own fit beats stock on 18 of 19
- own fit beats community on 17 of 19

## Command

```sh
cd python
python ../benchmark/public_arms.py --model path/to/SO-ARM100/Simulation/SO101/so101_new_calib.xml --fits fits --arms 20 --scan 300 --report ../benchmark/results/public_arms.md
```
