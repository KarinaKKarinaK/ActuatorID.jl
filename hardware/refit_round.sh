#!/bin/sh
# One refit round on the real SO-101: run the policy, refit the values on what the arm did,
# train the policy again on them.
#
#   sh hardware/refit_round.sh 1     # runs learned_gradient_so101_calibrated_mixed, writes ..._refit_r1
#   sh hardware/refit_round.sh 2     # runs ..._refit_r1, writes ..._refit_r2
#   python hardware/learned_policy.py score
#
# In simulation (hardware/results/so101_refit.md) one round took a policy trained on this
# arm from 14.1 to 5.9 mrad on another arm, and more rounds changed nothing.
set -eu
round=$1
pose=3:2500,2:1400,1:2047,4:2047,5:2047,6:2047
names=shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper
if [ "$round" = 1 ]; then policy=gradient_so101_calibrated_mixed; start=so101_calibrated_mixed
else policy=gradient_refit_r$((round - 1)); start=hardware/results/so101_refit_r$((round - 1)).toml; fi
logs=""
for seed in 11 12 13; do
    out=hardware/policy/real_learned_${policy}_$seed.csv
    python3 hardware/log_feetech_arm.py --pose $pose --names $names --move --amplitude 0.3 --rate 50 \
        --duration 12 --signal policy:hardware/policy/learned_$policy.csv:$seed --out $out
    logs="$logs $out"
done
julia --project -t 4 hardware/refit_policy.jl hardware/results/so101_refit_r$round.toml $start $logs
START=hardware/policy/learned_$policy.csv julia --project -t 4 hardware/gradient_policy.jl refit_r$round \
    hardware/results/so101_refit_r$round.toml
