#!/usr/bin/env bash
# Multi-world, multi-goal Nav2 benchmark (Phase 3).
# Usage: tools/run_benchmark.bash OUT_DIR GOALS_FILE RUNS "COND1 COND2 ..."
#   GOALS_FILE: one line per world, "<name>|<goal route>", where <name> is
#     "default" (packaged world) or a seed number (output/worlds/seed_<n>),
#     and the route is "x,y x,y ..." (see tools/pick_goals.py).
#   Conditions: on (terrain layer), off (no terrain layer), lidar (stock Nav2
#     lidar layers), or any "name=launch:=args" pair, e.g. "adaptive=slam_scan_mode:=adaptive".
# Each run is tools/run_slam_trial.bash; conditions alternate within a world.
# Bags: OUT_DIR/<world>_<condition>_<run>. Summarise with
#   python3 tools/summarize_ab.py --reference on --world s<n>=output/worlds/seed_<n> ... OUT_DIR/*
OUT="$1"; GOALS_FILE="$2"; RUNS="${3:-2}"; CONDS="${4:-on off}"
cd "$(dirname "${BASH_SOURCE[0]}")/.."
while IFS='|' read -r world goals; do
  [ -z "$world" ] && continue
  if [ "$world" = default ]; then prefix=d; wargs=""
  else prefix="s$world"; wargs="world_dir:=output/worlds/seed_$world"; fi
  for r in $(seq 1 "$RUNS"); do
    for c in $CONDS; do
      case $c in
        on) name=on; extra="" ;;
        off) name=off; extra="risk_enabled:=False" ;;
        lidar) name=lidar; extra="risk_enabled:=False lidar_obstacles:=True" ;;
        *=*) name="${c%%=*}"; extra="${c#*=}" ;;
        *) echo "unknown condition $c"; exit 1 ;;
      esac
      GOALS="$goals" tools/run_slam_trial.bash "$OUT/${prefix}_${name}_$r" $wargs $extra
    done
  done
done < "$GOALS_FILE"
