#!/usr/bin/env bash
# ============================================================================
# BeeWare Project - enregistre TOUTES les données du drone dans un ros2 bag
# compressé (zstd), dans ~/BeeWare-Project/logs/bag_<date>.
#
# Usage (sur la Pi, environnement ROS 2 sourcé) :
#   bash ~/BeeWare-Project/ros2_ws/scripts/record_bag.sh              # tout, sans vidéo
#   bash ~/BeeWare-Project/ros2_ws/scripts/record_bag.sh --video      # + images caméra
#   ros2 bag list ~/BeeWare-Project/logs/bag_*                        # voir les bags
#   ros2 bag play <bag>                                               # rejouer
# ============================================================================
set -euo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
LOGDIR="$HOME/BeeWare-Project/logs"
mkdir -p "$LOGDIR"
STAMP="$(date +%Y%m%d_%H%M%S)"
OUT="$LOGDIR/bag_$STAMP"

VIDEO=0
[ "${1:-}" = "--video" ] && VIDEO=1

# Topics à enregistrer (tout sauf la vidéo par défaut : lourd)
TOPICS=(
  /beeware/mavlink/#
  /beeware/rc/#
  /beeware/link/#
  /beeware/control/#
  /beeware/mode
  /beeware/mode_command
  /beeware/vision/#
  /beeware/dashboard
  /fmu/#
)
if [ "$VIDEO" = "1" ]; then
  TOPICS+=( /beeware/camera/# )
fi

echo "== Enregistrement ros2 bag -> $OUT"
echo "   topics: ${TOPICS[*]}"
echo "   Ctrl-C pour arrêter proprement."
ros2 bag record -o "$OUT" \
  --compression-mode file --compression-format zstd \
  --max-bag-size 0 \
  "${TOPICS[@]}"
