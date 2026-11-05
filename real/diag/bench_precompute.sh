#!/usr/bin/env bash
set -uo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"

usage() {
  cat <<USAGE
bench_precompute.sh - time complete/precompute_path.py on the midterm map

usage: bench_precompute.sh [--map YAML] [--candidates LIST] [--per-candidate]
                           [--parallel N] [--timeout SEC] [--logdir DIR] [--help]

  --map YAML        map to solve (default maps/track_newmap.yaml)
  --candidates L    candidate list for the full run (default: the script's own)
  --per-candidate   also time each candidate on its own with --parallel 1
  --parallel N      cores for the full run (default: the script's own)
  --timeout SEC     per-run limit (default 1800)
  --logdir DIR      write into DIR instead of logs/<model>_<host>_<stamp>

complete/ is never touched: the solver and its outputs are copied into
logs/tmp/ and run from there.
USAGE
}

MAP="$REPO/maps/track_newmap.yaml"
CANDS=""
PER=0
PARALLEL=""
RUN_TIMEOUT=1800
LOGDIR=""
while [ $# -gt 0 ]; do
  case "$1" in
    --map) MAP="$2"; shift 2 ;;
    --candidates) CANDS="$2"; shift 2 ;;
    --per-candidate) PER=1; shift ;;
    --parallel) PARALLEL="$2"; shift 2 ;;
    --timeout) RUN_TIMEOUT="$2"; shift 2 ;;
    --logdir) LOGDIR="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    *) echo "unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

RAW_MODEL="unknown"
[ -r /proc/device-tree/model ] && RAW_MODEL="$(tr -d '\0' < /proc/device-tree/model)"
case "$RAW_MODEL" in
  *Orin*) MODEL=PRO ;;
  *Nano*|*Jetson*) MODEL=LIMO1 ;;
  *) MODEL=SIM ;;
esac
HOST="$(hostname)"
CONFIG="$REPO/real/config/default_${MODEL}.yaml"
[ -f "$CONFIG" ] || CONFIG="$REPO/real/config/default_PRO.yaml"
STAMP="$(date +%Y%m%d_%H%M%S)"
[ -n "$LOGDIR" ] || LOGDIR="$REPO/logs/${MODEL}_${HOST}_${STAMP}"
mkdir -p "$LOGDIR"

WORK="$REPO/logs/tmp/bench_${MODEL}_${HOST}_${STAMP}"
mkdir -p "$WORK"
cp "$REPO/complete/precompute_path.py" "$REPO/complete/race_node.py" "$WORK/"
[ -f "$REPO/complete/lap_odom.npy" ] && cp "$REPO/complete/lap_odom.npy" "$WORK/"

NPROC="$(nproc 2>/dev/null || echo 1)"
WORLD="$REPO/src/limo_ros2/limo_car/worlds/roboracer/ifac_roboracer.world"
OUT="$LOGDIR/bench_precompute.md"

echo "model=$MODEL hostname=$HOST config=$CONFIG"
echo "map=$MAP cores=$NPROC workdir=$WORK"

DEF_CANDS="$(grep -oP "'candidates':\s*'\K[^']+" "$WORK/precompute_path.py" | head -1)"
DEF_PARALLEL="$(grep -oP "'parallel':\s*\K[0-9]+" "$WORK/precompute_path.py" | head -1)"
[ -n "$CANDS" ] || CANDS="$DEF_CANDS"
[ -n "$PARALLEL" ] || PARALLEL="$DEF_PARALLEL"

common=(--map_yaml "$MAP")
[ -f "$WORLD" ] && common+=(--world_file "$WORLD")
[ -f "$WORK/lap_odom.npy" ] && common+=(--lap_odom "$WORK/lap_odom.npy")

run_one() {
  local tag="$1"; shift
  local log="$WORK/run_${tag}.log"
  local t0 t1 rc
  echo "  run $tag"
  t0=$(date +%s.%N)
  timeout "$RUN_TIMEOUT" python3 "$WORK/precompute_path.py" \
    "${common[@]}" --out "$WORK/global_path_${tag}.npz" "$@" > "$log" 2>&1
  rc=$?
  t1=$(date +%s.%N)
  WALL=$(awk -v a="$t0" -v b="$t1" 'BEGIN{printf "%.2f", b-a}')
  BUILD=$(grep -oP 'build time=\K[0-9.]+' "$log" | tail -1)
  TOTAL=$(grep -oP 'total\(with save\)=\K[0-9.]+' "$log" | tail -1)
  VERDICT=$(grep -oE '\b(PASS|RETRY)\b' "$log" | head -1)
  LEN=$(grep -oP 'length=\K[0-9.]+' "$log" | head -1)
  MAXK=$(grep -oP 'max \|kappa\|=\K[0-9.]+' "$log" | head -1)
  EST=$(grep -oP 'ideal lap estimate=\K[0-9.]+' "$log" | head -1)
  NCAND=$(grep -c 'candidate seed_smooth' "$log")
  echo "    wall=${WALL}s build=${BUILD:-n/a}s verdict=${VERDICT:-n/a} rc=$rc"
  RC=$rc
}

{
  echo "# bench_precompute - $MODEL @ $HOST"
  echo
  echo "- date: $(date -Is)"
  echo "- config: \`$CONFIG\`"
  echo "- map: \`$MAP\`"
  echo "- cores available (nproc): **$NPROC**"
  echo "- solver copied to \`${WORK#$REPO/}\` so \`complete/\` output is untouched"
  echo
} > "$OUT"

echo "== full run =="
run_one full --candidates "$CANDS" --parallel "$PARALLEL"
FULL_WALL="$WALL"; FULL_BUILD="$BUILD"; FULL_TOTAL="$TOTAL"; FULL_RC="$RC"
FULL_V="$VERDICT"; FULL_LEN="$LEN"; FULL_K="$MAXK"; FULL_EST="$EST"; FULL_N="$NCAND"

{
  echo "## full run"
  echo
  echo "- candidates: \`$CANDS\`, parallel: **$PARALLEL** (of $NPROC cores)"
  echo "- wall time: **${FULL_WALL} s**, solver build time: **${FULL_BUILD:-n/a} s**, with save: ${FULL_TOTAL:-n/a} s"
  echo "- candidates actually evaluated: ${FULL_N:-0}"
  echo "- verdict: **${FULL_V:-n/a}**, length ${FULL_LEN:-n/a} m, max |kappa| ${FULL_K:-n/a} 1/m, ideal lap ${FULL_EST:-n/a} s"
  echo "- exit code: $FULL_RC"
  echo
  echo "### per-candidate lines from the full run"
  echo
  echo '```'
  grep 'candidate seed_smooth' "$WORK/run_full.log" || echo "(none printed)"
  echo '```'
  echo
} >> "$OUT"

if [ "$PER" -eq 1 ]; then
  echo "== per-candidate runs =="
  {
    echo "## per-candidate runs (each alone, --parallel 1)"
    echo
    echo "| candidate | wall s | build s | verdict | length m | max kappa | ideal lap s | rc |"
    echo "|---|---|---|---|---|---|---|---|"
  } >> "$OUT"
  IFS=',' read -ra VARIANTS <<< "$CANDS"
  for vtag in "${VARIANTS[@]}"; do
    safe="$(echo "$vtag" | tr ':' '_')"
    run_one "cand_$safe" --candidates "$vtag" --parallel 1
    echo "| \`$vtag\` | ${WALL} | ${BUILD:-n/a} | ${VERDICT:-n/a} | ${LEN:-n/a} | ${MAXK:-n/a} | ${EST:-n/a} | $RC |" >> "$OUT"
  done
  echo >> "$OUT"
fi

{
  echo "## logs"
  echo
  for f in "$WORK"/run_*.log; do
    echo "- \`${f#$REPO/}\` ($(wc -l < "$f") lines)"
  done
  echo
  echo "Raw solver output and the .npz files stay in logs/tmp/ and are gitignored."
  echo
} >> "$OUT"

echo "done: $OUT"
