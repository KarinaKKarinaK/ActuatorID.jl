#!/bin/bash
# Time a new user's first run: actuatorid setup, then calibrate twice, in a fresh venv and Julia depot.
#
#   benchmark/first_run.sh BASE [REPO]
#
# BASE: an empty folder for the venv, the depot and the cache (wiped first). REPO: the checkout whose
# python/ is installed and whose Julia code is used (default: this one). The package is installed with
# pip, its juliapkg.json pointed at REPO (as benchmark/startup.py does), JULIA_DEPOT_PATH starts with an
# empty depot (the ":" keeps Julia's own standard library caches behind it), 3 threads, nice 15.
# Julia itself comes from PATH when one is found; without it juliapkg downloads it once (about 230 MB).
# The Hugging Face cache is the usual one, so a dataset downloaded before is not timed again.
set -e
BASE=$1
ROOT=${2:-$(cd "$(dirname "$0")/.." && pwd)}
DATASET=${DATASET:-cagataydev/so101-tic-tac-toe}
rm -rf "$BASE"
mkdir -p "$BASE/cache/actuatorid"
cp -R ~/.cache/actuatorid/models "$BASE/cache/actuatorid/" 2>/dev/null || true  # --model so101, downloaded before
uv venv --quiet --seed --python 3.12 "$BASE/venv"
"$BASE/venv/bin/python" -m pip install -q "$ROOT/python[lerobot]" 2>/dev/null
SITE=$("$BASE/venv/bin/python" -c "import actuatorid, os; print(os.path.dirname(actuatorid.__file__))")
"$BASE/venv/bin/python" - "$SITE/juliapkg.json" "$ROOT" <<'PY'
import json, sys
path, root = sys.argv[1], sys.argv[2]
spec = json.load(open(path))
spec["packages"]["ActuatorID"] = {"uuid": spec["packages"]["ActuatorID"]["uuid"], "path": root, "dev": True}
json.dump(spec, open(path, "w"), indent=2)
PY
export HF_HOME="${HF_HOME:-$HOME/.cache/huggingface}" JULIA_DEPOT_PATH="$BASE/depot:" XDG_CACHE_HOME="$BASE/cache" \
    PYTHON_JULIACALL_THREADS=3 JULIA_NUM_THREADS=3 JULIA_NUM_PRECOMPILE_TASKS=3 NO_COLOR=1
unset ACTUATORID_JL_PATH
cd "$BASE"
now() { python3 -c 'import time; print(time.time())'; }
for step in setup calibrate_1 calibrate_2; do
    start=$(now)
    if [ $step = setup ]; then
        nice -n 15 "$BASE/venv/bin/actuatorid" setup 2>&1
    else
        nice -n 15 "$BASE/venv/bin/actuatorid" calibrate --hf-dataset "$DATASET" --model so101 --out "$BASE/$step" 2>&1
    fi
    echo "== $step $(python3 -c "print(round($(now) - $start, 1))") s"
done
grep -h "precompiled in" "$BASE/cache/actuatorid/julia-setup.log" || true
