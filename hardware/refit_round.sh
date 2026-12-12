#!/bin/sh
# One refit round on the real SO-101: run the policy, refit the values on what the arm did,
# train the policy again on them.
#
#   sh hardware/refit_round.sh XML 1     # runs learned_mujoco_ramp, writes learned_refit_r1
#   sh hardware/refit_round.sh XML 2     # runs learned_refit_r1, writes learned_refit_r2
# XML is the official so101_new_calib.xml. The policy is trained again in MuJoCo, with the
# servo firmware's ramp (Acceleration 254, which the runs set).
#   python hardware/learned_policy.py score
#
# In simulation (hardware/results/so101_refit.md) one round took a policy trained on this
# arm from 14.1 to 5.9 mrad on another arm, and more rounds changed nothing.
set -eu
# PORT=/dev/cu.usbmodem... picks the follower when more than one arm is plugged in
xml=$1
round=$2
pose=3:2500,2:1400,1:2047,4:2047,5:2047,6:2047
names=shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper
if [ "$round" = 1 ]; then policy=mujoco_ramp; start=so101_calibrated_mixed_ramp
else policy=refit_r$((round - 1)); start=hardware/results/so101_refit_r$((round - 1)).toml; fi
logs=""
for seed in 11 12 13; do
    out=hardware/policy/real_learned_${policy}_$seed.csv
    python3 hardware/log_feetech_arm.py ${PORT:+--port $PORT} --pose $pose --names $names --move --amplitude 0.3 --rate 50 --acceleration 254 \
        --duration 12 --signal policy:hardware/policy/learned_$policy.csv:$seed --out $out
    logs="$logs $out"
done
# check the line this prints: a refit that does not converge or leaves more than about 10 mrad
# means the logs or the arm are off, and the round should not go on
julia --project -t 4 hardware/refit_policy.jl hardware/results/so101_refit_r$round.toml $start $logs
(cd hardware && python3 learned_policy.py lm "$xml" results/so101_refit_r$round.toml^39.0 \
    policy/learned_refit_r$round.csv policy/learned_$policy.csv)
