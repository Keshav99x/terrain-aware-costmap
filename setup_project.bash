#!/usr/bin/env bash
# Source this file in each new terminal: source ./setup_project.bash

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  printf 'ROS 2 Jazzy was not found at /opt/ros/jazzy.\n' >&2
  return 1 2>/dev/null || exit 1
fi

source /opt/ros/jazzy/setup.bash

project_root="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ -f "${project_root}/install/setup.bash" ]]; then
  source "${project_root}/install/setup.bash"
fi

export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RCUTILS_COLORIZED_OUTPUT=1

printf 'Costmap project environment ready: ROS %s, domain %s\n' \
  "${ROS_DISTRO}" "${ROS_DOMAIN_ID}"

