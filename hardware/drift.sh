#!/bin/sh
# Does the fit go stale as the servos warm up? The same step log played again and again on
# the follower, temperature logged; hardware/drift.py scores every run.
#
#   PORT=/dev/cu.usbmodem... sh hardware/drift.sh [runs]     # default 15, about 8 minutes
set -eu
mkdir -p hardware/logs_drift
for run in $(seq 1 "${1:-15}"); do
    python3 hardware/log_feetech_arm.py ${PORT:+--port $PORT} --pose 3:2500,2:1400,1:2047,4:2047,5:2047,6:2047 \
        --names shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper --move --amplitude 0.3 --rate 100 \
        --signal file:hardware/logs_arm2/so101_mid_steps1.csv --full --out hardware/logs_drift/so101_steps1_run$run.csv 2>&1 | tail -1
done
