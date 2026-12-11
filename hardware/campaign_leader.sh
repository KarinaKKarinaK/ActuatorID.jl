#!/bin/sh
# The single-joint test moves of hardware/campaign.sh for an SO-101 leader arm. The
# leader has a handle where the follower has a gripper and folds onto itself in the
# follower's poses, so every joint is tested around a pose that was set by hand and
# read from the arm. Counts are for one calibrated leader; read your own first.
#
#   PORT=/dev/cu.usbmodemXXXX sh hardware/campaign_leader.sh
set -u
port=${PORT:+--port $PORT}
out=${OUT:-hardware/logs_leader}
mkdir -p "$out"
log() {  # joint name, servo, centre, lowest and highest count, amplitude, servos to hold
    for run in "big1 steps $6 8" "big2 steps $6 8" "half steps $(echo "$6 / 2" | bc -l | cut -c1-5) 8" \
               "slow slow $6 16" "random1 random:1 $6 10" "random2 random:2 $6 10"; do
        set -- "$1" "$2" "$3" "$4" "$5" "$6" "$7" $run
        python hardware/log_feetech.py --id "$2" --centre "$3" --low "$4" --high "$5" --hold "$7" \
            --signal "$9" --amplitude "${10}" --duration "${11}" --out "$out/leader_$1_$8.csv" ${FULL:-} $port --move | tail -1
    done
}
# the pose: elbow 1731, shoulder lift 1901, base 2143, wrist 1899, wrist roll 2010; the elbow moves first
log shoulder_pan  1 2143  766 3328 0.4 "3:1731,2:1901,4:1899,5:2010,6"
log shoulder_lift 2 1901  835 3259 0.3 "3:1731,1:2143,4:1899,5:2010,6"
log elbow_flex    3 1731  929 3165 0.3 "2:1901,1:2143,4:1899,5:2010,6"
log wrist_flex    4 1899  874 3221 0.4 "3:1731,2:1901,1:2143,5:2010,6"
log wrist_roll    5 2010  145 3949 0.4 "3:1731,2:1901,1:2143,4:1899,6"
log gripper       6 1800 1376 2719 0.3 "3:1731,2:1901,1:2143,4:1899,5:2010"
