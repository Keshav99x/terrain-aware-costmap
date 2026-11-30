#!/usr/bin/env bash

failures=0

check_command() {
  local command_name="$1"
  if command -v "${command_name}" >/dev/null 2>&1; then
    printf '[OK] command: %s\n' "${command_name}"
  else
    printf '[MISSING] command: %s\n' "${command_name}"
    failures=$((failures + 1))
  fi
}

check_package() {
  local package_name="$1"
  if dpkg-query -W -f='${db:Status-Abbrev}' "${package_name}" 2>/dev/null | grep -q '^ii'; then
    printf '[OK] package: %s\n' "${package_name}"
  else
    printf '[MISSING] package: %s\n' "${package_name}"
    failures=$((failures + 1))
  fi
}

if [[ -f /opt/ros/jazzy/setup.bash ]]; then
  source /opt/ros/jazzy/setup.bash
else
  printf '[MISSING] /opt/ros/jazzy/setup.bash\n'
  failures=$((failures + 1))
fi

set -u

for command_name in ros2 gz colcon rosdep vcs cmake g++ git; do
  check_command "${command_name}"
done

for package_name in \
  ros-jazzy-desktop \
  ros-dev-tools \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-slam-toolbox \
  ros-jazzy-ros-gz \
  ros-jazzy-robot-localization \
  ros-jazzy-nav2-minimal-tb3-sim \
  gz-harmonic; do
  check_package "${package_name}"
done

if rosdep db >/dev/null 2>&1; then
  printf '[OK] rosdep database initialized\n'
else
  printf '[ACTION REQUIRED] rosdep needs: sudo rosdep init && rosdep update\n'
  failures=$((failures + 1))
fi

printf 'Gazebo: '
gz sim --version | head -n 1
printf 'ROS distribution: %s\n' "${ROS_DISTRO:-not sourced}"

if (( failures > 0 )); then
  printf 'Environment check finished with %d issue(s).\n' "${failures}"
  exit 1
fi

printf 'Environment check passed.\n'
