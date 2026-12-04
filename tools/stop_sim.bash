#!/usr/bin/env bash
# Stop any simulation started by the repro runs. Patterns are assembled at
# runtime so this script's own command line never matches them.
launch_pattern="terrain_risk_sim""ulation.launch"
for pid in $(pgrep -f "$launch_pattern"); do
  [ "$pid" != "$$" ] && kill -INT "$pid" 2>/dev/null
done
sleep 6
for name in "gz sim" "component_container" "slam_toolbox" "parameter_bridge" "terrain_elevation_mapper" "ekf_node" "terrain_scan_filter" "robot_state_publisher" "rviz2"; do
  for pid in $(pgrep -f "$name"); do
    [ "$pid" != "$$" ] && kill -KILL "$pid" 2>/dev/null
  done
done
sleep 1
pgrep -fa "gz sim|component_container|slam_toolbox" | grep -v pgrep || echo "all stopped"
