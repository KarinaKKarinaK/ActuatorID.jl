#!/usr/bin/env bash
# Fit the SO-100/SO-101 actuator values on public LeRobot datasets recorded by other people,
# and write the error on the held-out episode. Results: hardware/results/lerobot_community.md
#
# Needs: pip install "./python[lerobot]" huggingface_hub   (no Hugging Face login needed)
# The runs for the results used a copy of python/ (version 0.10.0) whose juliapkg.json points
# at this checkout ("path": "<repo>", "dev": true) instead of the GitHub main branch.
#
#   bash hardware/lerobot_community.sh [work dir]      # default: ./lerobot_community
set -euo pipefail
W=${1:-lerobot_community}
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

# In these the first files hold one episode each, so six files give six episodes.
download RoboColosseum/so101-upright-bottle robocolosseum 6 v3
download RebelDot/single_so101_cubes rebeldot 6 v3
download DecisionFacts/Physical_AI_SO101_Pipe_And_Joint_Sorting_Task decisionfacts 6 v3
# One file holds 104 episodes.
download IlyaGusev/so101_pick_gum ilyagusev 1 v3
download youliangtan/so101-table-cleanup youliangtan 4 v2.1
# Not used: dreamscale-labs/so101-pick-place is a copy of lerobot/svla_so101_pickplace.

# All of them store joints as -100..100 over the calibrated range (LeRobot default), so the
# angles are nominal: 200 degrees of range is assumed for every joint.
fit() {  # name episodes...
    local name=$1; shift
    actuatorid-lerobot "$W/data/$name.parquet" --units normalized --range-deg 200 \
        --episodes "$@" --out "$W/out/$name" | tee "$W/out/$name.log"
}
fit robocolosseum 0 1 2 3 4 5
fit rebeldot 0 1 2 3 4 5
fit ilyagusev 0 1 2 3 4 5
# Long episodes (about 55 s and 28 s), so fewer of them keep each fit short.
fit decisionfacts 0 1 2
fit youliangtan 0 1 2 3
