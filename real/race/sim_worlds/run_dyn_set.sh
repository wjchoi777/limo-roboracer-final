#!/usr/bin/env bash
# usage: PLANNER=offset|frenet CASES="d1 d2 ..." PREFIX=t3a bash t3_run.sh
set -uo pipefail
cd /home/wj/LIMO_GAZEBO/ws_limo_humble
NPZ=$PWD/logs/tmp/preflight_heading_20261110_1601/artifacts/path.npz
DYN=$PWD/real/race/sim_worlds/generated_dyn
PLANNER="${PLANNER:-offset}"
PREFIX="${PREFIX:-t3}"
CASES="${CASES:-d1 d2 d3 d4 d5 d6 d7 d8}"
case_script() { case "$1" in d8) echo $PWD/real/race/sim_worlds/relocate_obstacles.py;; *) echo $PWD/real/race/sim_worlds/vehicle_obstacle.py;; esac; }

case_world() { case "$1" in d1|d2|d3|d4) echo $DYN/rival_clean.world;; d5|d6) echo $DYN/rival_static2.world;; d7) echo $DYN/rival_final3.world;; d8) echo $DYN/relocate2.world;; esac; }
case_mover() { case "$1" in d1) echo lead03;; d2) echo lead06;; d3) echo lead095;; d4) echo stopgo;; d5) echo lead03;; d6) echo lead06;; d7) echo final;; d8) echo relocate;; esac; }
case_mode()  { case "$1" in d7) echo race;; *) echo q2;; esac; }
case_laps()  { case "$1" in d7) echo 10;; *) echo 3;; esac; }
case_dur()   { case "$1" in d1|d5) echo 700;; d7) echo 1100;; *) echo 520;; esac; }

for c in $CASES; do
  W=$(case_world $c); M=$(case_mover $c); MODE=$(case_mode $c); L=$(case_laps $c); DUR=$(case_dur $c)
  META=${W%.world}.json
  TAG="${PREFIX}_${c}_${PLANNER}"
  echo "=== $TAG: world $(basename $W) mover $M mode $MODE laps $L duration $DUR"
  WORLD=$W MOVER=$M MOVER_ARGS="--meta $META" MOVER_DURATION=$((DUR+120)) MOVER_SCRIPT=$(case_script $c) \
    RACE_TIMEOUT=$((DUR+150)) LOCK_WAIT=3600 \
    timeout $((DUR+400)) bash real/race/tools/run_sim.sh "$TAG" \
      --mode $MODE --laps $L --duration $DUR --stall-timeout 8 \
      --path-npz $NPZ --planner $PLANNER > logs/tmp/final/${TAG}.log 2>&1
  echo "  exit=$? $(python3 logs/tmp/final/summarize_runs.py logs/tmp/$TAG 2>/dev/null)"
done
echo "T3_DONE $PREFIX $PLANNER"
