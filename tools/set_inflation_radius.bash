#!/usr/bin/env bash
set -eo pipefail

if [[ $# -ne 1 ]]; then
  printf 'Usage: %s RADIUS_METERS\n' "$0" >&2
  exit 2
fi

radius="$1"
if [[ ! "${radius}" =~ ^[0-9]+([.][0-9]+)?$ ]]; then
  printf 'Radius must be a non-negative number in meters.\n' >&2
  exit 2
fi

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "${project_root}/setup_project.bash"
set -u
export ROS2CLI_DISABLE_DAEMON=1

global_node="/global_costmap/global_costmap"
local_node="/local_costmap/local_costmap"
running_nodes="$(ros2 node list)"

if ! grep -Fxq "${global_node}" <<< "${running_nodes}"; then
  printf 'The global costmap is not running. Start the study simulation first.\n' >&2
  exit 1
fi

if ! grep -Fxq "${local_node}" <<< "${running_nodes}"; then
  printf 'The local costmap is not running. Start the study simulation first.\n' >&2
  exit 1
fi

ros2 param set "${global_node}" inflation_layer.inflation_radius "${radius}"
ros2 param set "${local_node}" inflation_layer.inflation_radius "${radius}"

printf 'Global costmap: '
ros2 param get "${global_node}" inflation_layer.inflation_radius
printf 'Local costmap:  '
ros2 param get "${local_node}" inflation_layer.inflation_radius
