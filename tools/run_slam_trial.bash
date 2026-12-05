#!/usr/bin/env bash
# Headless SLAM accuracy trial: launch the terrain simulation, drive a fixed
# sequence of Nav2 goals, record an MCAP bag with /tf and /ground_truth/odom,
# then shut down. Evaluate with tools/slam_ate.py.
# Usage: tools/run_slam_trial.bash OUT_DIR [launch args...]
# Goals (map frame, all on terrain under 11 deg): GOALS env var, default
# "-3.0,0.5 -1.42,-1.27 0.16,1.50 -3.0,0.5". GOAL_TIMEOUT per goal (s, default 80).

OUT="$(realpath -m "$1")"; shift
GOALS="${GOALS:--3.0,0.5 -1.42,-1.27 0.16,1.50 -3.0,0.5}"
GOAL_TIMEOUT="${GOAL_TIMEOUT:-80}"
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source setup_project.bash >/dev/null
source install/setup.bash
rm -rf "$OUT"; mkdir -p "$(dirname "$OUT")"
# Leftover nodes from an earlier run (same names, dead clock) break bringup
# and duplicate TF; stop them first and record what was found.
tools/stop_sim.bash > "$OUT.cleanup.log" 2>&1
LOG="$OUT.launch.log"
# Up to two launch attempts: a lost lifecycle reply can still break bringup.
for attempt in 1 2; do
  setsid ros2 launch costmap_research_bringup terrain_risk_simulation.launch.py headless:=True use_rviz:=False "$@" > "$LOG" 2>&1 &
  LPID=$!
  ACTIVE=0
  for i in $(seq 1 90); do
    sleep 2
    if grep -q "lifecycle_manager_navigation.*Managed nodes are active" "$LOG"; then ACTIVE=1; break; fi
    grep -q "Failed to bring up all requested nodes" "$LOG" && break
    # Gazebo can abort in Ogre2 sensor rendering at startup (seen 1 in 8).
    grep -q "\[gz-1\]: process has died" "$LOG" && break
  done
  [ "$ACTIVE" = 1 ] && break
  cp "$LOG" "$OUT.launch_attempt$attempt.log"
  kill -INT -- -$LPID 2>/dev/null; sleep 12; kill -KILL -- -$LPID 2>/dev/null
  pkill -f "gz sim" 2>/dev/null; tools/stop_sim.bash >> "$OUT.cleanup.log" 2>&1; sleep 3
done
if [ "$ACTIVE" != 1 ]; then
  echo "INVALID: Nav2 did not become active" > "$OUT.goals.log"
  echo "done $OUT: INVALID (Nav2 bringup failed twice, see $LOG)"
  exit 1
fi
sleep 10
# Record the SLAM parameters actually in use (proves which override loaded).
for name in distance_variance_penalty angle_variance_penalty minimum_distance_penalty minimum_angle_penalty; do
  echo "$name $(ros2 param get /slam_toolbox $name 2>&1 | awk '{print $NF}')"
done > "$OUT.params.log"
ros2 bag record -s mcap -o "$OUT" /tf /tf_static /ground_truth/odom /odometry/filtered \
  /scan_filtered /cmd_vel /terrain/risk_grid /terrain/elevation_grid /local_costmap/costmap \
  /slam_health /slam_health/degraded /scan_degrader/active > "$OUT.bag.log" 2>&1 &
BPID=$!
sleep 3
: > "$OUT.goals.log"
for g in $GOALS; do
  x=${g%,*}; y=${g#*,}; t0=$SECONDS
  result=$(timeout "$GOAL_TIMEOUT" ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
    "{pose: {header: {frame_id: map}, pose: {position: {x: $x, y: $y}, orientation: {w: 1.0}}}}" 2>&1 \
    | grep -o "Goal finished with status: [A-Z]*" | awk '{print $NF}')
  echo "goal ($x,$y) ${result:-TIMEOUT} $((SECONDS - t0)) s" >> "$OUT.goals.log"
done
# Background jobs of a non-interactive shell ignore SIGINT, so stop with TERM.
kill -TERM $BPID 2>/dev/null; wait $BPID
kill -INT -- -$LPID 2>/dev/null; sleep 12; kill -KILL -- -$LPID 2>/dev/null
pkill -f "gz sim" 2>/dev/null
tools/stop_sim.bash >> "$OUT.cleanup.log" 2>&1
echo "done $OUT: $(awk '{print $3}' "$OUT.goals.log" | sort | uniq -c | tr '\n' ' ')"
