#!/usr/bin/env bash
# ============================================================================
# BeeWare Project - installe la chaîne de liaison UART Pixhawk <-> Raspberry Pi :
#
#   Pixhawk TELEM2 (/dev/ttyAMA0, 921600 bauds)
#        |
#   mavlink-router  (seul maître du port série)
#        |-- UDP 127.0.0.1:14660 --> MicroXRCEAgent udp4  (topics micro-ROS /fmu/*)
#        |-- UDP 127.0.0.1:14661 --> beeware_link/mavlink_bridge_node (tout le MAVLink)
#        \-- TCP 5760             --> QGroundControl (via tunnel SSH)
#
# Usage (sur la Pi, une seule fois) :
#   sudo bash ~/BeeWare-Project/ros2_ws/scripts/setup_link.sh
# ============================================================================
set -euo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"

echo "== 1. Installation de mavlink-router =="
if ! command -v mavlink-router >/dev/null 2>&1; then
    sudo apt-get update
    sudo apt-get install -y mavlink-router
fi
command -v mavlink-router

echo "== 2. Configuration de mavlink-router =="
sudo mkdir -p /etc/mavlink-router
sudo cp "$WS/scripts/mavlink-router.conf" /etc/mavlink-router/main.conf

echo "== 3. Droits d'accès au port UART =="
sudo usermod -a -G dialout "$USER"

echo "== 4. Service systemd mavlink-router =="
sudo cp "$WS/scripts/systemd/mavlink-router.service" /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable mavlink-router.service

echo "== 5. MicroXRCEAgent bascule en UDP (via mavlink-router) =="
AGENT_BIN="$(command -v MicroXRCEAgent || true)"
if [ -z "$AGENT_BIN" ]; then
    for c in /usr/local/bin/MicroXRCEAgent /usr/bin/MicroXRCEAgent; do
        [ -x "$c" ] && AGENT_BIN="$c" && break
    done
fi
if [ -n "$AGENT_BIN" ]; then
    sudo mkdir -p /etc/systemd/system/micro-xrce-agent.service.d
    sudo sed "s|/usr/bin/MicroXRCEAgent|$AGENT_BIN|" \
        "$WS/scripts/systemd/micro-xrce-agent-udp.conf" \
        > /etc/systemd/system/micro-xrce-agent.service.d/override.conf
    echo "   (agent trouvé : $AGENT_BIN)"
else
    echo "   !! MicroXRCEAgent introuvable : adaptez ExecStart dans l'override."
fi

echo "== 6. Redémarrage des services =="
sudo systemctl restart mavlink-router.service || sudo systemctl start mavlink-router.service
sudo systemctl restart micro-xrce-agent.service || true
sudo systemctl daemon-reload

echo
echo "== Vérification =="
echo "  mavlink-router : sudo systemctl status mavlink-router.service"
echo "  agent micro-ROS: sudo systemctl status micro-xrce-agent.service"
echo "  flux MAVLink vu : ros2 launch beeware_bringup link.launch.py"
echo "                    puis : ros2 topic echo /beeware/link/status"
echo
echo "Note : si mavlink-router n'est pas disponible, laissez MicroXRCEAgent en série"
echo "directe et désactivez le pont MAVLink (start_link:=false) : la RC passera alors"
echo "par /fmu/out/manual_control_input."
