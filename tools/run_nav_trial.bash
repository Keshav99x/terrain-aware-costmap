#!/usr/bin/env bash
# Headless navigation trial: launch the terrain simulation, send one Nav2
# goal, record an MCAP bag (with /ground_truth/odom), then shut down.
# Usage: tools/run_nav_trial.bash OUT_DIR GOAL_X GOAL_Y DURATION_S [launch args...]
# Analyse with tools/analyze_nav_bag.py and tools/plot_nav_runs.py.
# Run tools/stop_sim.bash afterwards if anything is left running.

OUT="$(realpath -m "$1")"; GX="$2"; GY="$3"; DUR="$4"; shift 4
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source setup_project.bash >/dev/null
source install/setup.bash
rm -rf "$OUT"; mkdir -p "$(dirname "$OUT")"
LOG="$OUT.launch.log"
setsid ros2 launch costmap_research_bringup terrain_risk_simulation.launch.py headless:=True use_rviz:=False "$@" > "$LOG" 2>&1 &
LPID=$!
for i in $(seq 1 90); do
  sleep 2
  grep -q "lifecycle_manager_navigation.*Managed nodes are active" "$LOG" && break
done
sleep 8
timeout -s INT $((DUR + 5)) ros2 bag record -s mcap -o "$OUT" /odom /imu /scan /scan_filtered /tf /tf_static \
  /cmd_vel /map /terrain/risk_grid /terrain/diagnostics /ground_truth/odom /plan \
  /odometry/filtered /global_costmap/costmap > "$OUT.bag.log" 2>&1 &
BPID=$!
sleep 3
timeout "$DUR" ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: $GX, y: $GY, z: 0.0}, orientation: {w: 1.0}}}}" \
  > "$OUT.goal.log" 2>&1
kill -INT $BPID 2>/dev/null; wait $BPID
kill -INT -- -$LPID 2>/dev/null; sleep 12; kill -KILL -- -$LPID 2>/dev/null
pkill -f "gz sim" 2>/dev/null
echo "done: $(tail -2 "$OUT.goal.log" | tr '\n' ' ')"
