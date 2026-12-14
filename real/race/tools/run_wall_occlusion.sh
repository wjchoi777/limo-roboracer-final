#!/usr/bin/env bash
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
repo="$(cd "$here/../../.." && pwd)"
[[ $# == 3 || $# == 4 ]] || {
  echo "usage: bash real/race/tools/run_wall_occlusion.sh TAG MAP_YAML GLOBAL_PATH_NPZ [PATH_INDEX]" >&2
  exit 2
}
tag="$1"
[[ "$tag" =~ ^[[:alnum:]_-]+$ ]] || exit 2
map="$(timeout 5s realpath -e "$2")"
path="$(timeout 5s realpath -e "$3")"
path_index="${4:-120}"
world_tools="$repo/real/race/sim_worlds"
export WORKSPACE_ROOT="${WORKSPACE_ROOT:-$repo}"
scenes="$WORKSPACE_ROOT/logs/tmp/$tag-scenarios"
cfg="$scenes/robot-sim.yaml"
[[ ! -e "$scenes" ]] || {
  echo "refusing to overwrite existing evidence: $scenes" >&2
  exit 2
}
timeout 35s python3 "$world_tools/gen_wall_occlusion.py" "$map" "$path" "$scenes" --path-index "$path_index"
timeout 10s python3 - "$repo/real/config/robot.yaml" "$cfg" <<'PY'
import sys
import yaml
with open(sys.argv[1]) as f:
    config = yaml.safe_load(f)
config['topics']['scan'] = '/scan_real_like'
with open(sys.argv[2], 'w') as f:
    yaml.safe_dump(config, f)
PY
SIM_SPAWN="$(timeout 5s python3 -c 'import json,sys; print(*json.load(open(sys.argv[1]))["spawn"])' "$scenes/scenario.json")"
export SIM_SPAWN
export LOCK_WAIT="${LOCK_WAIT:-30}"
export RACE_TIMEOUT=40
export SCAN_FILTER=/scan_real_like
export SCAN_FILTER_ARGS="--profile PRO --drop 0 --blocked-count 0"
printf -v LOC_ARGS '%q ' --map-yaml "$map" --config "$cfg" "--initial-pose=${SIM_SPAWN// /,}" --settle 12
printf -v RACE_CMD '%q ' timeout 35s python3 -u "$world_tools/probe_wall_occlusion.py" \
  "$scenes/scenario.json" "$map" "$cfg" --seconds 7
export LOC_ARGS RACE_CMD
for scenario in clear crowd; do
  if ! timeout -k 15s 210s env WORLD="$scenes/$scenario.world" \
    bash "$here/run_sim.sh" "$tag-$scenario" --config "$cfg"; then
    test -s "$WORKSPACE_ROOT/logs/tmp/$tag-$scenario/wall_occlusion.json" || exit 1
  fi
  test -s "$WORKSPACE_ROOT/logs/tmp/$tag-$scenario/wall_occlusion.json"
done
