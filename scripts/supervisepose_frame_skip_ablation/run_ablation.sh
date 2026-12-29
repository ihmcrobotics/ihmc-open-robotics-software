#!/bin/bash
# One frame-skip ablation run: run_ablation.sh <alex|h1> <sequence> <foundationpose|supervisepose>
# Starts the robot's ablation runner, sends "play" once its control subscription is up, and waits for it to exit.
set -u
ROBOT=$1; SEQ=$2; MODE=$3
D=$(cd "$(dirname "$0")" && pwd)
export ROS_DOMAIN_ID=166
if [ "$ROBOT" = alex ]; then
  CP=$D/alex.cp; MAIN=us.ihmc.alex.hardware.AlexSupervisePoseFrameSkipAblation; TOPIC=/alex_supervisepose_demo/control
else
  CP=$D/unitree-h1.cp; MAIN=us.ihmc.unitree.hardware.H1SupervisePoseFrameSkipAblation; TOPIC=/h1_supervisepose_demo/control
fi
OUT=$HOME/supervisepose_frame_skip_ablation/$ROBOT/$SEQ/$MODE
mkdir -p "$OUT/../logs"
LOG=$OUT/../logs/$MODE.log
rm -f "$OUT/summary.json"
echo "=== $ROBOT $SEQ $MODE -> $LOG"

if pgrep -f FrameSkipAblation > /dev/null; then echo "Another ablation run is still running:"; pgrep -af FrameSkipAblation; exit 1; fi

# unitree-h1 bundles a jros2.properties that whitelists 127.0.0.1 only, which cuts it off from the Docker nodes.
# An empty whitelist (as in ~/.ihmc/jros2.properties) takes priority over it.
java -Dfastdds.interface.whitelist= -Xmx12g -cp "$(cat "$CP")" "$MAIN" "$SEQ" "$MODE" > "$LOG" 2>&1 &
PID=$!
# Stopping this script (Ctrl-C, closing the tab) also stops the Java run.
trap 'kill $PID 2>/dev/null; sleep 3; kill -9 $PID 2>/dev/null' EXIT INT TERM

# Send play once the demo subscribes (retry until the ablation logs its first frame).
sleep 15
for i in $(seq 1 30); do
  kill -0 $PID 2>/dev/null || break
  timeout 20 ros2 topic pub --once -w 1 "$TOPIC" std_msgs/msg/String "{data: play}" > /dev/null 2>&1
  sleep 5
  grep -q "Received PLAY command" "$LOG" && { echo "play sent"; break; }
done

# Safety timeout: 20 minutes per run.
for i in $(seq 1 1200); do
  kill -0 $PID 2>/dev/null || break
  # A missed registration never recovers during the warm-up loop: give up after 40 rewinds (~3.5 min) so it can be retried.
  if [ "$(grep -c 'replaying the warm-up' "$LOG")" -ge 40 ]; then echo "STALLED: never started tracking"; break; fi
  sleep 1
done
if kill -0 $PID 2>/dev/null; then
  echo "TIMEOUT: stopping $PID"; kill $PID; sleep 10; kill -9 $PID 2>/dev/null
fi
wait $PID 2>/dev/null
if [ -f "$OUT/summary.json" ]; then cat "$OUT/summary.json"; else echo "NO SUMMARY for $ROBOT $SEQ $MODE"; tail -20 "$LOG"; fi
