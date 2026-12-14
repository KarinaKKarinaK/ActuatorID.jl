#!/bin/sh
# Run the policies trained in MuJoCo by hardware/learned_policy.py on the real SO-101
# follower, closed loop at 50 Hz: each reads the angles and sets the commands. Three
# target sequences, each policy on each, in turns so that warm-up and drift hit every
# policy alike. "none" sends the target itself.
#
#   python hardware/learned_policy.py train path/to/so101_new_calib.xml
#   sh hardware/learned_policy.sh
#   python hardware/learned_policy.py score > hardware/results/so101_learned_policy.md
#
# Every command stays within 0.3 rad of the mid pose. Same pose and names as hardware/campaign_arm.sh.
set -eu
# PORT=/dev/cu.usbmodem... picks the follower when more than one arm is plugged in
pose=3:2500,2:1400,1:2047,4:2047,5:2047,6:2047
names=shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper
# SETS="official actuatorid_mixed" runs only those; SUFFIX=_launch writes to its own folder
folder=hardware/policy${SUFFIX:-}
for run in 1 2 3; do
    for policy in ${SETS:-none official actuatorid actuatorid_mixed gradient_so101_calibrated_mixed gradient_other_six_arms mujoco_ramp mujoco_ramp_or_not}; do
        file=hardware/policy/learned_$policy.npz
        [ -f "$file" ] || file=hardware/policy/learned_$policy.csv  # trained in Julia, hardware/gradient_policy.jl
        python3 hardware/log_feetech_arm.py ${PORT:+--port $PORT} --pose $pose --names $names --move --amplitude 0.3 --rate 50 --acceleration 254 \
            --duration 12 --signal policy:$file:$run --out $folder/real_learned_${policy}_$run.csv
    done
done
