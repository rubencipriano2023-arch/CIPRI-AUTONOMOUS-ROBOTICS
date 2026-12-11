#!/usr/bin/env bash
# CIPRI Autonomous Robotics - grava o mapa atual do SLAM em maps/<nome>.*
#
#   maps/<nome>.posegraph + .data  -> mapa do slam_toolbox (usado no modo de localização)
#   maps/<nome>.pgm + .yaml        -> imagem do mapa (para ver ou usar noutras ferramentas)
#
# Uso (com o sistema a correr em modo de mapeamento):
#   ./scripts/save_map.sh [nome]
# Depois, para navegar nesse mapa:
#   ros2 launch cipri_bringup cipri_full.launch.py slam_mode:=localization map:=$PWD/maps/<nome>
set -e

ROS_DISTRO="${ROS_DISTRO:-jazzy}"
WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAME="${1:-cipri_map_$(date +%Y%m%d_%H%M%S)}"
TARGET="${WS_DIR}/maps/${NAME}"

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
mkdir -p "${WS_DIR}/maps"

echo ">> A gravar o pose graph do slam_toolbox (${TARGET}.posegraph)..."
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '${TARGET}'}"

echo ">> A gravar a imagem do mapa (${TARGET}.pgm / .yaml)..."
ros2 run nav2_map_server map_saver_cli -f "${TARGET}" --ros-args -p use_sim_time:=true

echo ""
echo ">> Mapa gravado em maps/${NAME}.*"
echo ">> Para localizar o robô neste mapa:"
echo "   ros2 launch cipri_bringup cipri_full.launch.py slam_mode:=localization map:=${TARGET}"
