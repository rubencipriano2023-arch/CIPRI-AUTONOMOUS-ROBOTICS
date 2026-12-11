#!/usr/bin/env bash
# CIPRI Autonomous Robotics - compila o workspace
set -e

ROS_DISTRO="${ROS_DISTRO:-jazzy}"
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${WS_DIR}"

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"

colcon build --symlink-install \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

echo ""
echo ">> Compilação concluída. Em cada terminal novo execute:"
echo "   source ${WS_DIR}/install/setup.bash"
