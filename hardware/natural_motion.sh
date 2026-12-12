#!/bin/sh
# Natural motion: a follower copying a leader moved by hand (hardware/teleoperate.py),
# replayed in MuJoCo. Run 1 is used by the fits called "mixed" (two step logs of the
# second day and this run); runs 2 to 6 are in no fit.
#
#   sh hardware/natural_motion.sh path/to/SO-ARM100/Simulation/SO101/so101_new_calib.xml > hardware/results/so101_natural_motion.md
set -eu
echo "A real SO-101 follower copying a leader moved by hand, five runs of 60 s, replayed in MuJoCo."
echo "Error against the real arm in mrad RMS. No run here was used in a fit."
table() {  # title, then options for the replay
    title=$1; shift
    printf "\n%s\n\n" "$title"
    python3 hardware/replay_mujoco.py "$model" "$@" --pose 2047,1400,2500,2047,2047,2047 hardware/logs_teleop/so101_teleop[2-6].csv |
        awk -F'|' '{print} NR > 2 {for (i = 3; i <= 9; i++) sum[i] += $i; n++} END {printf "| mean of %d runs |", n; for (i = 3; i <= 9; i++) printf " %.1f |", sum[i] / n; print ""}'
}
model=$1
table "Official model as distributed"
table "ActuatorID.jl, fitted on two step logs of the first day" --fitted hardware/results/so101_calibrated.toml
table "ActuatorID.jl, mixed fit" --fitted hardware/results/so101_calibrated_mixed.toml
table "mujoco.sysid, fitted on the same two step logs of the first day" --fitted hardware/results/so101_sysid.toml
table "mujoco.sysid, the same, given the delays fitted here" --fitted hardware/results/so101_sysid_delay.toml
table "mujoco.sysid, mixed fit" --fitted hardware/results/so101_sysid_mixed.toml
table "mujoco.sysid, mixed fit, given the delays of the mixed fit here" --fitted hardware/results/so101_sysid_mixed_delay.toml
table "mujoco.sysid, fitting its own delay (hardware/sysid_so101.py ... fit)" --fitted hardware/results/so101_sysid_fitdelay.toml
table "mujoco.sysid, mixed fit, fitting its own delay" --fitted hardware/results/so101_sysid_mixed_fitdelay.toml
