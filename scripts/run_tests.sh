#!/usr/bin/env bash
# CIPRI Autonomous Robotics - corre os testes unitários (gtest C++ + pytest Python)
set -e

ROS_DISTRO="${ROS_DISTRO:-jazzy}"
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${WS_DIR}"

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
[ -f install/setup.bash ] || ./scripts/build.sh
# shellcheck disable=SC1091
source install/setup.bash

colcon test --packages-select cipri_control cipri_navigation --event-handlers console_direct+
colcon test-result --verbose
