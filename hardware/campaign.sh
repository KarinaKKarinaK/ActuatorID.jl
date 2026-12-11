#!/bin/sh
# Record the full set of test moves on a real SO-101, one joint at a time, with the
# elbow raised so that the wrist and gripper move in free air. Counts are for one
# calibrated arm; check the ranges of yours before running this.
#
#   sh hardware/campaign.sh
set -u
# PORT picks the arm when two are connected; PREFIX names the files (default so101)
port=${PORT:+--port $PORT}
prefix=${PREFIX:-so101}
elbow=${ELBOW:-2700}   # count the elbow is raised to while another joint is tested
out=${OUT:-hardware/logs}   # FULL=--full also records speed, load, voltage, temperature and current
mkdir -p "$out"
log() {  # joint name, servo, centre, lowest and highest count, amplitude, servos to hold
    for run in "big1 steps $6 8" "big2 steps $6 8" "half steps $(echo "$6 / 2" | bc -l | cut -c1-5) 8" \
               "slow slow $6 16" "random1 random:1 $6 10" "random2 random:2 $6 10"; do
        set -- "$1" "$2" "$3" "$4" "$5" "$6" "$7" $run
        python hardware/log_feetech.py --id "$2" --centre "$3" --low "$4" --high "$5" --hold "$7" \
            --signal "$9" --amplitude "${10}" --duration "${11}" --out "$out/${prefix}_$1_$8.csv" ${FULL:-} $port --move | tail -1
    done
}
log shoulder_pan  1 2047  675 3419 0.5 "3:$elbow,2,4,5,6"
log shoulder_lift 2 1400  852 3243 0.3 "3:$elbow,1,4,5,6"
log elbow_flex    3 2500  939 3156 0.4 "1,2,4,5,6"
log wrist_flex    4 2047  929 3165 0.4 "3:$elbow,1,2,5,6"
log wrist_roll    5 2047  131 3963 0.5 "3:$elbow,1,2,4,6"
log gripper       6 2047 1312 2783 0.4 "3:$elbow,1,2,4,5"
