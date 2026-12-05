#!/usr/bin/env bash
# Stop any simulation started by the project launches and trial scripts.
# Patterns are assembled at runtime so this script's own command line never
# matches them. Bag recorders are only stopped when they write under this
# project's output/ folder.
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Never stop this script or any of its ancestors (a calling shell's command
# line may contain one of the patterns, e.g. in a grep).
ancestors=" $$ "
pid=$$
while [ "$pid" -gt 1 ] 2>/dev/null; do
  pid=$(awk '{print $4}' "/proc/$pid/stat" 2>/dev/null) || break
  [ -z "$pid" ] && break
  ancestors="$ancestors$pid "
done
mine() { case "$ancestors" in *" $1 "*) return 1 ;; *) return 0 ;; esac; }
for pattern in "terrain_risk_sim""ulation.launch" "test_zone_sim""ulation.launch"; do
  for pid in $(pgrep -f "$pattern"); do mine "$pid" && kill -INT "$pid" 2>/dev/null; done
done
for pid in $(pgrep -f "ros2 bag ""record -s mcap -o $root/output"); do
  mine "$pid" && kill -TERM "$pid" 2>/dev/null
done
sleep 6
for name in "gz ""sim" "component_""container" "sync_slam_""toolbox_node" "parameter_""bridge" \
    "terrain_elevation_""mapper" "ekf_""node" "terrain_scan_""filter" "robot_state_""publisher" \
    "rviz""2" "map_saver_""server" "nav2_lifecycle_manager/""lifecycle_manager" \
    "bringup_""watchdog" "adaptive_scan_""gate" "scan_""degrader" "ros2 action ""send_goal" \
    "terrain_risk_sim""ulation.launch" "test_zone_sim""ulation.launch" \
    "ros2 bag ""record -s mcap -o $root/output"; do
  for pid in $(pgrep -f "$name"); do
    mine "$pid" && kill -KILL "$pid" 2>/dev/null
  done
done
sleep 1
left=$(pgrep -fa "gz ""sim|component_""container|sync_slam_""toolbox_node|ekf_""node" | grep -v pgrep)
[ -z "$left" ] && echo "all stopped" || echo "still running: $left"
