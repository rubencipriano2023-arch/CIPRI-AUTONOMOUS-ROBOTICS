#!/usr/bin/env bash
# CIPRI Autonomous Robotics - instala as dependências (Ubuntu 24.04 + ROS 2 Jazzy já instalado)
set -e

ROS_DISTRO="${ROS_DISTRO:-jazzy}"
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

if [ ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
  echo "ERRO: ROS 2 ${ROS_DISTRO} não encontrado em /opt/ros/${ROS_DISTRO}."
  echo "Instale primeiro o ROS 2: https://docs.ros.org/en/${ROS_DISTRO}/Installation.html"
  exit 1
fi

echo ">> A instalar pacotes de sistema..."
sudo apt-get update
sudo apt-get install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-opencv \
  python3-numpy \
  python3-pytest \
  build-essential \
  gdb \
  "ros-${ROS_DISTRO}-ros-gz" \
  "ros-${ROS_DISTRO}-slam-toolbox" \
  "ros-${ROS_DISTRO}-nav2-map-server" \
  "ros-${ROS_DISTRO}-xacro" \
  "ros-${ROS_DISTRO}-robot-state-publisher" \
  "ros-${ROS_DISTRO}-joint-state-publisher-gui" \
  "ros-${ROS_DISTRO}-cv-bridge" \
  "ros-${ROS_DISTRO}-rviz2" \
  "ros-${ROS_DISTRO}-teleop-twist-keyboard"

echo ">> A resolver dependências com rosdep..."
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
  sudo rosdep init
fi
rosdep update
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
cd "${WS_DIR}"
rosdep install --from-paths src --ignore-src -r -y --rosdistro "${ROS_DISTRO}"

echo ">> Dependências instaladas. Próximo passo: ./scripts/build.sh"
