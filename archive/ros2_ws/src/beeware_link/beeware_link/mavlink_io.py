#!/usr/bin/env python3
"""
BeeWare Project - accès bas niveau au flux MAVLink (émission + réception).

Ce module ne dépend PAS de ROS : il est partagé entre le nœud pont
(mavlink_bridge_node) et l'outil en ligne de commande (mavlink_cli).

Transports supportés (paramètre `url`) :
  - "serial:/dev/ttyAMA0:921600" : liaison UART directe avec la Pixhawk
    (à n'utiliser que si MicroXRCEAgent est arrêté, car un seul processus
    peut ouvrir le port série) ;
  - "udp:127.0.0.1:14661"        : via mavlink-router (configuration recommandée,
    voir ros2_ws/scripts/setup_link.sh). Le port local est bindé et l'adresse
    de mavlink-router est apprise à la première réception.

Le parsing/encodage des trames MAVLink v1/v2 est assuré par pymavlink.
"""

import socket

from pymavlink import mavutil

try:
    import serial  # pyserial
    _HAS_SERIAL = True
except ImportError:  # pragma: no cover
    serial = None
    _HAS_SERIAL = False


# Composant MAVLink utilisé par l'ordinateur de bord (RPi 5).
SRC_SYSTEM = 255
SRC_COMPONENT = mavutil.mavlink.MAV_COMP_ID_ONBOARD_COMPUTER  # 191

# Correspondance nom de mode PX4 -> custom_mode du message SET_MODE.
# (mode principal PX4 en octet de poids faible, sous-mode AUTO en octet suivant)
PX4_CUSTOM_MODES = {
    'manual': 1,
    'altctl': 2,
    'posctl': 3,
    'auto': 4,
    'acro': 5,
    'offboard': 6,
    'stabilized': 7,
    'rattitude': 8,
    'takeoff': 4 | (2 << 8),
    'hold': 4 | (3 << 8),      # AUTO.LOITER
    'loiter': 4 | (3 << 8),
    'mission': 4 | (4 << 8),   # AUTO.MISSION
    'rtl': 4 | (5 << 8),       # AUTO.RTL
    'land': 4 | (6 << 8),      # AUTO.LAND
}

MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1

MAV_CMD_ARM_DISARM = 400
MAV_CMD_SET_MESSAGE_INTERVAL = 511


def msg_id_from_name(name):
    """Retourne l'identifiant numérique d'un message MAVLink à partir de son nom
    (ex: 'ATTITUDE' -> 30). Lève KeyError si inconnu."""
    attr = 'MAVLINK_MSG_ID_' + name.strip().upper()
    if not hasattr(mavutil.mavlink, attr):
        raise KeyError(f"Message MAVLink inconnu : {name}")
    return getattr(mavutil.mavlink, attr)


class MavlinkIO:
    """Flux MAVLink brut (lecture non bloquante / écriture) + parseur pymavlink."""

    def __init__(self, url):
        self.url = url
        # Instance pymavlink utilisée uniquement pour parser/encoder (pas de fichier).
        self.mav = mavutil.mavlink.MAVLink(None, srcSystem=SRC_SYSTEM, srcComponent=SRC_COMPONENT)
        self._peer = None  # adresse distante apprise (UDP)
        self._sock = None
        self._ser = None

        if url.startswith('serial:'):
            if not _HAS_SERIAL:
                raise RuntimeError("pyserial n'est pas installé (pip install pyserial)")
            parts = url.split(':')  # serial:/dev/ttyAMA0:921600
            port = parts[1]
            baud = int(parts[2]) if len(parts) > 2 else 921600
            self._ser = serial.Serial(port, baud, timeout=0)
        elif url.startswith('udp:'):
            parts = url.split(':')  # udp:HOST:PORT
            host = parts[1]
            port = int(parts[2])
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self._sock.bind((host, port))
            self._sock.setblocking(False)
        else:
            raise ValueError(f"URL de transport non supportée : {url!r} "
                             "(attendu: 'serial:/dev/ttyAMA0:921600' ou 'udp:127.0.0.1:14661')")

    def read(self):
        """Lit les octets disponibles (non bloquant). Retourne b'' si rien."""
        if self._ser is not None:
            n = self._ser.in_waiting
            return self._ser.read(n) if n else b''
        data = b''
        try:
            while True:
                chunk, addr = self._sock.recvfrom(65535)
                self._peer = addr  # on apprend l'adresse de mavlink-router
                data += chunk
        except BlockingIOError:
            pass
        return data

    def write(self, data):
        """Envoie des octets bruts vers la Pixhawk (via le transport)."""
        if self._ser is not None:
            self._ser.write(data)
        elif self._sock is not None and self._peer is not None:
            self._sock.sendto(data, self._peer)

    def parse(self, data):
        """Parse une trame reçue -> liste de messages pymavlink."""
        if not data:
            return []
        return self.mav.parse_buffer(data)

    def send(self, msg):
        """Encode et envoie un message pymavlink."""
        self.write(msg.pack(self.mav))

    def send_heartbeat(self):
        """Heartbeat de l'ordinateur de bord (utile à PX4 et à QGroundControl)."""
        msg = self.mav.heartbeat_encode(
            mavutil.mavlink.MAV_TYPE_ONBOARD_CONTROLLER,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            mavutil.mavlink.MAV_MODE_FLAG_MANUAL_INPUT_ENABLED,
            0,
            mavutil.mavlink.MAV_STATE_ACTIVE,
        )
        self.send(msg)

    def send_command_long(self, target_system, command, params=(0.0,) * 7, confirmation=0):
        """Envoie un COMMAND_LONG (param1..param7)."""
        params = list(params) + [0.0] * (7 - len(params))
        msg = self.mav.command_long_encode(
            target_system, mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1,
            command, confirmation, *params[:7])
        self.send(msg)

    def send_arm(self, target_system, arm=True):
        self.send_command_long(target_system, MAV_CMD_ARM_DISARM,
                               (1.0 if arm else 0.0,))

    def send_set_mode(self, target_system, mode_name):
        """Demande un changement de mode de vol PX4 (ex: 'offboard', 'rtl')."""
        if mode_name not in PX4_CUSTOM_MODES:
            raise KeyError(f"Mode PX4 inconnu : {mode_name!r} "
                           f"(dispo: {sorted(PX4_CUSTOM_MODES)})")
        msg = self.mav.set_mode_encode(target_system, MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                       PX4_CUSTOM_MODES[mode_name])
        # SET_MODE n'a pas de champ target_system ; on l'envoie en broadcast,
        # on informe aussi via COMMAND_LONG DO_SET_MODE pour cibler la Pixhawk.
        self.send(msg)
        self.send_command_long(target_system, 176,  # MAV_CMD_DO_SET_MODE
                               (MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                                PX4_CUSTOM_MODES[mode_name], 0.0))

    def send_set_message_interval(self, target_system, message_name, hz):
        """Demande à la Pixhawk de streamer un message à la fréquence donnée (Hz).
        hz <= 0 -> intervalle par défaut de PX4 ; -1 -> arrêt du stream."""
        msg_id = msg_id_from_name(message_name)
        interval_us = -1 if hz == -1 else int(1e6 / hz) if hz > 0 else 0
        self.send_command_long(target_system, MAV_CMD_SET_MESSAGE_INTERVAL,
                               (float(msg_id), float(interval_us)))

    def close(self):
        if self._ser is not None:
            self._ser.close()
        if self._sock is not None:
            self._sock.close()
