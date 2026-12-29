#!/bin/bash
# All 24 frame-skip ablation runs: 12 sequences x {foundationpose, supervisepose}.
# Both modes of a sequence run back to back (same FoundationPose instance), then it waits for the instance manager
# to retire that instance (stale after 180 s, max 1 active) before the next sequence.
D=$(cd "$(dirname "$0")" && pwd)
RUNS=(
  "alex bottle_1" "alex bottle_2" "alex bottle_3"
  "alex charge_1" "alex charge_2"
  "alex door_lever_1" "alex door_lever_2"
  "alex storage_container_1" "h1 storage_container_2"
  "alex trash_can_1" "h1 trash_can_2" "h1 trash_can_3"
)
first=1
for run in "${RUNS[@]}"; do
  set -- $run
  if [ $first -eq 0 ]; then echo "--- waiting 190 s for the previous FoundationPose instance to retire"; sleep 190; fi
  first=0
  for mode in foundationpose supervisepose; do
    if [ -f "$HOME/supervisepose_frame_skip_ablation/$1/$2/$mode/summary.json" ] && [ "${RERUN:-0}" != 1 ]; then
      echo "=== $1 $2 $mode already done, skipping"; continue
    fi
    bash $D/run_ablation.sh "$1" "$2" "$mode"
  done
done
echo "ALL RUNS DONE"
