#!/bin/bash
# Runs only the ablation runs that have no summary yet, up to 3 attempts each.
D=$(cd "$(dirname "$0")" && pwd)
R=$HOME/supervisepose_frame_skip_ablation
first=1
for e in "h1 storage_container_2" "h1 trash_can_2" "h1 trash_can_3" "alex trash_can_1"; do
  set -- $e; ran=0
  for m in foundationpose supervisepose; do
    [ -f "$R/$1/$2/$m/summary.json" ] && { echo "$1 $2 $m already done"; continue; }
    # Let the previous sequence's FoundationPose instance go stale (180 s) before a new one is needed.
    if [ $ran = 0 ] && [ $first = 0 ]; then sleep 190; fi
    ran=1; first=0
    for a in 1 2 3; do
      echo "--- attempt $a"; bash $D/run_ablation.sh $1 $2 $m
      [ -f "$R/$1/$2/$m/summary.json" ] && break
    done
  done
done
echo "MISSING RUNS DONE"
