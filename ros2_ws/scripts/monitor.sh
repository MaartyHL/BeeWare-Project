#!/usr/bin/env bash
# ============================================================================
# BeeWare Project - monitoring temps réel en SSH (dashboard condensé).
#
# Usage (sur la Pi, ROS 2 sourcé, drone allumé) :
#   bash ~/BeeWare-Project/ros2_ws/scripts/monitor.sh
#
# Affiche en continu (rafraîchi ~5 Hz) :
#   mode ROS, armé/offboard, batterie, GPS, altitude, position, attitude,
#   canaux RC, cible ArUco, état du lien MAVLink.
# ============================================================================
set -euo pipefail

echo "Dashboard BeeWare — Ctrl-C pour quitter."
echo "(si rien ne s'affiche : lancer d'abord le launch beeaware)"
echo
watch -n 0.3 --color ros2 topic echo /beeware/dashboard --once 2>/dev/null \
  || ros2 topic echo /beeware/dashboard
