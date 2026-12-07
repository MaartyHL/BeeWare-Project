#!/usr/bin/env bash
# ============================================================================
# BeeWare Project - dépendances logicielles du workspace (à lancer UNE FOIS sur
# la Pi, dans l'environnement ROS 2 sourcé : source /opt/ros/humble/setup.bash)
#
#   bash ~/BeeWare-Project/ros2_ws/scripts/install_deps.sh
# ============================================================================
set -euo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "== Paquets ROS (si absents) =="
sudo apt-get update
sudo apt-get install -y "ros-${ROS_DISTRO:-humble}-sensor-msgs" || true

echo "== Dépendances Python de l'environnement ROS (pymavlink, pyserial) =="
python3 -m pip install -r "$WS/requirements.txt"

echo "== Dépendances du Python système pour la vision (picamera2, opencv) =="
sudo apt-get install -y python3-picamera2 python3-opencv || \
    /usr/bin/python3 -m pip install --break-system-packages picamera2 opencv-contrib-python || true

echo "== Terminé. Build du workspace :"
echo "   cd ~/BeeWare-Project/ros2_ws && colcon build --symlink-install"
echo "   source ~/BeeWare-Project/ros2_ws/source_beeware.sh"
