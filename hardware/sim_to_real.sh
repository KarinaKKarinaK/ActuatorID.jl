#!/bin/sh
# Before and after: real SO-101 moves replayed in MuJoCo with the official model as
# distributed and with the calibrated actuator values.
#
#   sh hardware/sim_to_real.sh path/to/SO-ARM100/Simulation/SO101/so101_new_calib.xml > hardware/results/so101_sim_to_real.md
set -eu
logs="hardware/logs/so101_arm_small.csv hardware/logs/so101_arm_steps1.csv hardware/logs/so101_arm_steps2.csv hardware/logs/so101_arm_big.csv"
echo "Real SO-101 whole-arm moves replayed in MuJoCo, error against the real arm in mrad RMS."
echo "The calibration was fitted on arm_small and arm_big; arm_steps1 and arm_steps2 were kept out."
printf "\nOfficial model as distributed\n\n"
python3 hardware/replay_mujoco.py "$1" $logs
printf "\nOfficial model with the calibrated actuator values (hardware/results/so101_calibrated.toml)\n\n"
python3 hardware/replay_mujoco.py "$1" --fitted hardware/results/so101_calibrated.toml $logs
printf "\nOfficial model with the values mujoco.sysid fits to the same two logs from the same start (hardware/sysid_so101.py)\n\n"
python3 hardware/replay_mujoco.py "$1" --fitted hardware/results/so101_sysid.toml $logs
