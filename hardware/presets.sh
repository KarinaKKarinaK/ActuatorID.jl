#!/usr/bin/env bash
# Fit actuator values on public LeRobot datasets of SO-101, SO-100 and Koch arms and keep
# them as presets in python/actuatorid/presets/. Results: hardware/results/presets.md
#
# Needs: pip install "./python[lerobot]" huggingface_hub   (no Hugging Face login needed)
# The runs for the results used python/ of this checkout (version 0.11.0) with juliapkg
# pointing at this checkout ("path": "<repo>", "dev": true), as in lerobot_community.sh,
# and JULIA_NUM_THREADS=2 per fit, four or five fits at a time.
#
#   bash hardware/presets.sh [work dir]      # default: ./presets_work
# Only fits that beat "no model" on every arm joint of the held-out episode are copied by
# hand to python/actuatorid/presets/<arm>_<short>.toml (see presets.md).
set -euo pipefail
W=${1:-presets_work}
REPO=$(cd "$(dirname "$0")/.." && pwd)
mkdir -p "$W/data" "$W/out"

# Download the first n data files of a dataset and join them into $W/data/<name>.parquet.
# Format v3 names them file-000.parquet ..., v2.1 has one file per episode. Read only with pandas.
download() {  # repo name files format
    python3 -I - "$1" "$W/data/$2" "$3" "$4" <<'PY'
import sys, pandas as pd
from huggingface_hub import hf_hub_download
repo, out, n, form = sys.argv[1], sys.argv[2], int(sys.argv[3]), sys.argv[4]
name = "data/chunk-000/file-{:03d}.parquet" if form == "v3" else "data/chunk-000/episode_{:06d}.parquet"
parts = [pd.read_parquet(hf_hub_download(repo, name.format(i), repo_type="dataset", local_dir=out)) for i in range(n)]
pd.concat(parts, ignore_index=True).to_parquet(f"{out}.parquet")
PY
}

fit() {  # name units episodes...   (extra actuatorid-lerobot arguments in $EXTRA)
    local name=$1 units=$2; shift 2
    local unit_args=(--units degrees)
    [ "$units" = normalized ] && unit_args=(--units normalized --range-deg 200)
    actuatorid-lerobot "$W/data/$name.parquet" "${unit_args[@]}" ${EXTRA:-} \
        --episodes "$@" --out "$W/out/$name" | tee "$W/out/$name.log"
}

# SO-101: the five datasets of lerobot_community.sh. Joints stored as -100..100 over the
# calibrated range, so angles are nominal (200 degrees of range assumed).
download RoboColosseum/so101-upright-bottle robocolosseum 6 v3
download RebelDot/single_so101_cubes rebeldot 6 v3
download DecisionFacts/Physical_AI_SO101_Pipe_And_Joint_Sorting_Task decisionfacts 6 v3
download IlyaGusev/so101_pick_gum ilyagusev 1 v3
download youliangtan/so101-table-cleanup youliangtan 4 v2.1
fit robocolosseum normalized 0 1 2 3 4 5
fit rebeldot normalized 0 1 2 3 4 5
fit ilyagusev normalized 0 1 2 3 4 5
fit decisionfacts normalized 0 1 2
fit youliangtan normalized 0 1 2 3

# SO-100: recorded with the older LeRobot calibration ("main_" joint names), stored in degrees,
# but with that calibration's zero, not the model's. Arm description: the default (SO-101).
download lerobot/svla_so100_pickplace svla_pickplace 1 v3
download jccj/so100_block_in_cup jccj 6 v2.1
download 00ri/so100_battery 00ri 6 v2.1
fit svla_pickplace degrees 0 1 2 3 4 5
fit jccj degrees 0 1 2 3 4 5
fit 00ri degrees 0 1 2 3 4 5

# Koch: degrees, older calibration. Arm description and start values of the MuJoCo Menagerie
# Koch model (validation/data/koch, made by validation/mujoco_arm.py).
download lerobot/koch_pick_place_5_lego koch5lego 1 v3
EXTRA="--arm $REPO/validation/data/koch/arm.toml --start $REPO/validation/data/koch/start.toml" \
    fit koch5lego degrees 0 1 2 3
