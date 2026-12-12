#!/bin/sh
# Play the commands designed in MuJoCo by hardware/sim_to_real_policy.py on the real
# SO-101 follower, three times each, in turns so that warm-up and drift hit every set alike.
#
#   python hardware/sim_to_real_policy.py design path/to/so101_new_calib.xml
#   sh hardware/sim_to_real_policy.sh
#   python hardware/sim_to_real_policy.py score > hardware/results/so101_policy.md
#
# Every joint moves at most 0.3 rad from the mid pose. Same pose and names as hardware/campaign_arm.sh.
set -eu
# PORT=/dev/cu.usbmodem... picks the follower when more than one arm is plugged in
pose=3:2500,2:1400,1:2047,4:2047,5:2047,6:2047
names=shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper
for run in ${RUNS:-1 2 3}; do  # RUNS="2 3" adds runs without redoing the first
    folder=hardware/policy${ARM:+/$ARM}${SUFFIX:-}${SLOW:+_slow}
    sets="plain official mujoco_sysid mujoco_sysid_delays actuatorid actuatorid_mixed actuatorid_ramp"
    [ "${ARM:-}" = leader ] && sets="plain official mujoco_sysid actuatorid"
    sets=${SETS:-$sets}  # SETS="plain actuatorid" runs only those
    for set in $sets; do
        python3 hardware/log_feetech_arm.py ${PORT:+--port $PORT} --pose $pose --names $names --move --amplitude 0.3 --rate 100 --acceleration 254 \
            --duration 12 --signal file:$folder/commands_$set.csv --out $folder/real_${set}_$run.csv
    done
done
