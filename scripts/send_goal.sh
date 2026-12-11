#!/usr/bin/env bash
# CIPRI Autonomous Robotics - envia um objetivo de navegação pela linha de comandos
# Uso: ./scripts/send_goal.sh <x> <y>      (ex.: ./scripts/send_goal.sh 3.5 4.0)
set -e

if [ $# -lt 2 ]; then
  echo "Uso: $0 <x> <y>"
  exit 1
fi

ROS_DISTRO="${ROS_DISTRO:-jazzy}"
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"

ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'map'}, pose: {position: {x: $1, y: $2, z: 0.0}, orientation: {w: 1.0}}}"
