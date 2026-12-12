#!/bin/sh
# The calibration fitted on two logs of the first day, replayed in MuJoCo on the 42
# whole-arm logs recorded the next day (hardware/campaign_arm.sh): three poses, two of
# them new, and moves of random steps the fit never saw. No value is refitted here.
#
#   sh hardware/second_day.sh path/to/SO-ARM100/Simulation/SO101/so101_new_calib.xml > hardware/results/so101_second_day.md
set -eu
echo "Real SO-101 whole-arm moves of 2026-12-11 replayed in MuJoCo, error against the real arm in mrad RMS."
echo "All fitted values are from two logs of 2026-12-10 in the mid pose; nothing here was used in a fit."
table() {  # title, then options for the replay
    title=$1; shift
    printf "\n%s\n\n" "$title"
    for item in "mid 2047,1400,2500,2047,2047,2047" "high 2047,1700,2200,2047,2047,2047" "side 2500,1400,2500,2300,2047,2047"; do
        set -- "$@" ${item}; eval pose=\${$#}; eval name=\${$(($# - 1))}
        python3 hardware/replay_mujoco.py "$model" $options --pose "$pose" hardware/logs_arm/so101_"$name"_*.csv hardware/logs_arm2/so101_"$name"_*.csv | { [ "$name" = mid ] && cat || tail -n +3; }
        set --
    done | awk -F'|' '{print} NR > 2 {for (i = 3; i <= 9; i++) sum[i] += $i; n++} END {printf "| mean of %d logs |", n; for (i = 3; i <= 9; i++) printf " %.1f |", sum[i] / n; print ""}'
}
model=$1
options="" table "Official model as distributed"
options="--fitted hardware/results/so101_calibrated.toml" table "Official model with the calibrated actuator values (hardware/results/so101_calibrated.toml)"
options="--fitted hardware/results/so101_sysid.toml" table "Official model with the values mujoco.sysid fitted to the same two logs (hardware/results/so101_sysid.toml)"
options="--fitted hardware/results/so101_sysid_delay.toml" table "The same, with mujoco.sysid given the delays fitted here before it fits the rest (hardware/results/so101_sysid_delay.toml)"
options="--fitted hardware/results/so101_sysid_fitdelay.toml" table "The same two logs, with mujoco.sysid fitting its own delay (hardware/results/so101_sysid_fitdelay.toml)"
