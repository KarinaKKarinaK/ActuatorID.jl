#!/bin/sh
# Record whole-arm moves on a real SO-101: three poses, steps of three sizes and random
# moves, all joints at once. About 12 minutes. Counts are for one calibrated arm;
# check the ranges of yours before running this.
#
#   OUT=hardware/logs_arm sh hardware/campaign_arm.sh
set -u
# PORT picks the arm when two are connected; PREFIX names the files (default so101)
port=${PORT:+--port $PORT}
prefix=${PREFIX:-so101}
out=${OUT:-hardware/logs_arm}
mkdir -p "$out"
names=shoulder_pan,shoulder_lift,elbow_flex,wrist_flex,wrist_roll,gripper
run() {  # pose name, pose, file name, then options for the logger
    pose_name=$1; pose=$2; name=$3; shift 3
    python hardware/log_feetech_arm.py --pose "$pose" --names "$names" --out "$out/${prefix}_${pose_name}_$name.csv" ${FULL:-} $port "$@" --move | tail -1
}
# the elbow goes up first and comes down last in every pose
for item in "mid 3:2500,2:1400,1:2047,4:2047,5:2047,6:2047" "high 3:2200,2:1700,1:2047,4:2047,5:2047,6:2047" "side 3:2500,2:1400,1:2500,4:2300,5:2047,6:2047"; do
    set -- $item
    run "$1" "$2" small --amplitude 0.1
    run "$1" "$2" steps1 --amplitude 0.2
    run "$1" "$2" steps2 --amplitude 0.2
    run "$1" "$2" big --amplitude 0.3
    for seed in ${SEEDS:-1 2 3}; do
        run "$1" "$2" "random$seed" --amplitude 0.25 --signal "random:$seed" --duration 15
    done
done
