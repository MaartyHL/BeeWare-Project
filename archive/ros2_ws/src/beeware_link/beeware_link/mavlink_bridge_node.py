#!/usr/bin/env python3
"""
BeeWare Project - Pont MAVLink complet : récupère TOUTES les données de la Pixhawk
et les publie de façon organisée dans ROS 2.

Rôle :
  - lit en continu le flux MAVLink arrivant de la Pixhawk (UART via
    mavlink-router, ou UART directe selon le paramètre `url`) ;
  - republie CHAQUE type de message MAVLink sur son propre topic JSON :
        /beeware/mavlink/<nom_du_message>   (std_msgs/String, payload JSON)
    ex : /beeware/mavlink/attitude, /beeware/mavlink/gps_raw_int, ...
  - publie le topic brut optionnel /beeware/mavlink/raw_in (UInt8MultiArray) ;
  - publie des topics typés pour les données utilisées par le contrôle :
        /beeware/rc/channels  (beeware_msgs/RcChannels, depuis RC_CHANNELS)
  - publie /beeware/link/status (JSON, 1 Hz) : statistiques de réception ;
  - sur réception d'une commande JSON sur /beeware/link/tx, envoie la commande
    MAVLink correspondante à la Pixhawk (voir mavlink_cli) ;
  - demande à la Pixhawk les streams listés dans `request_streams` ;
  - envoie un heartbeat d'ordinateur de bord à `heartbeat_hz`.

Exécution : ros2 run beeware_link mavlink_bridge_node
(ou via ros2 launch beeware_bringup link.launch.py)
"""

import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy

from std_msgs.msg import String, UInt8MultiArray
from beeware_msgs.msg import RcChannels

from beeware_link.mavlink_io import MavlinkIO


def _json_default(o):
    """Sérialise les champs bytes des messages MAVLink en hexadécimal."""
    if isinstance(o, (bytes, bytearray)):
        return o.hex()
    return str(o)


class MavlinkBridgeNode(Node):
    def __init__(self):
        super().__init__('mavlink_bridge_node')

        # ---------- Paramètres (voir config/link.yaml) ----------
        self.declare_parameter('url', 'udp:127.0.0.1:14661')
        self.declare_parameter('heartbeat_hz', 1.0)
        self.declare_parameter('publish_raw', False)
        self.declare_parameter('topic_hz_cap', 25.0)  # 0 = aucune limite
        # Liste des streams demandés à la Pixhawk : "NOM:hz,NOM:hz,..."
        self.declare_parameter('request_streams',
                               'HEARTBEAT:1,SYS_STATUS:1,BATTERY_STATUS:1,POWER_STATUS:1,'
                               'GPS_RAW_INT:2,GLOBAL_POSITION_INT:2,LOCAL_POSITION_NED:20,'
                               'ATTITUDE:30,ATTITUDE_QUATERNION:20,VFR_HUD:5,RC_CHANNELS:10,'
                               'STATUSTEXT:2,HOME_POSITION:1,NAV_CONTROLLER_OUTPUT:5,'
                               'POSITION_TARGET_LOCAL_NED:5,ATTITUDE_TARGET:5,'
                               'HIGHRES_IMU:10,SCALED_IMU3:5,RAW_IMU:5,SCALED_PRESSURE:2,'
                               'DISTANCE_SENSOR:5,OPTICAL_FLOW_RAD:5,ESC_STATUS:2,'
                               'SERVO_OUTPUT_RAW:10,ACTUATOR_OUTPUTS:10,EKF_STATUS_REPORT:2,'
                               'VIBRATION:2,SYSTEM_TIME:1,TIMESYNC:1,MISSION_CURRENT:1')

        p = lambda name: self.get_parameter(name).value
        self.url = str(p('url'))
        self.heartbeat_hz = float(p('heartbeat_hz'))
        self.publish_raw = bool(p('publish_raw'))
        self.topic_hz_cap = float(p('topic_hz_cap'))
        self.request_streams = str(p('request_streams'))

        # ---------- Transport MAVLink ----------
        self.io = MavlinkIO(self.url)
        self.target_system = 1  # système par défaut tant qu'aucun heartbeat reçu

        # ---------- QoS ----------
        # Topics de données haut débit : BEST_EFFORT comme côté micro-ROS.
        self.qos_data = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                   history=HistoryPolicy.KEEP_LAST, depth=10)
        self.qos_rc = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 history=HistoryPolicy.KEEP_LAST, depth=5)

        self.pubs = {}          # nom de message -> (publisher, dernier envoi)
        self.raw_pub = self.create_publisher(UInt8MultiArray, '/beeware/mavlink/raw_in',
                                             self.qos_data) if self.publish_raw else None
        self.rc_pub = self.create_publisher(RcChannels, '/beeware/rc/channels', self.qos_rc)
        self.status_pub = self.create_publisher(String, '/beeware/link/status', 10)

        # Commandes entrantes (JSON) envoyées par mavlink_cli.
        self.create_subscription(String, '/beeware/link/tx', self.on_tx_command, 10)

        # ---------- Statistiques ----------
        self.rx_bytes = 0
        self.msg_counts = {}
        self.start_time = time.time()

        # ---------- Timers ----------
        self.create_timer(1.0 / 200.0, self.poll)              # lecture du flux (200 Hz)
        if self.heartbeat_hz > 0:
            self.create_timer(1.0 / self.heartbeat_hz, self.send_heartbeat)
        self.create_timer(1.0, self.publish_status)
        self.create_timer(1.0, self.request_streams_once)      # demande initiale des streams
        self._streams_requested = False

        self.get_logger().info(f"Pont MAVLink démarré sur {self.url} "
                               f"(topics JSON sur /beeware/mavlink/*, RC sur /beeware/rc/channels)")

    # ---------- Flux entrant ----------

    def poll(self):
        """Lit tous les octets MAVLink en attente et publie chaque message."""
        data = self.io.read()
        if not data:
            return
        self.rx_bytes += len(data)
        if self.raw_pub is not None:
            msg = UInt8MultiArray()
            msg.data = list(data)
            self.raw_pub.publish(msg)
        for m in self.io.parse(data):
            self.handle_message(m)

    def handle_message(self, m):
        mtype = m.get_type()
        self.msg_counts[mtype] = self.msg_counts.get(mtype, 0) + 1
        if mtype == 'HEARTBEAT':
            self.target_system = m.get_srcSystem() or self.target_system

        # Topic JSON par type de message : /beeware/mavlink/<type>
        self.publish_json(mtype, m)

        # Topic typé pour les canaux RC (utilisé par le nœud de pilotage)
        if mtype == 'RC_CHANNELS':
            rc = RcChannels()
            rc.header.stamp = self.get_clock().now().to_msg()
            count = int(getattr(m, 'chancount', 0))
            values = [int(getattr(m, f'chan{i}_raw', 0) or 0) for i in range(1, 19)]
            rc.channels = (values + [0] * 18)[:18]
            rc.channel_count = count
            rc.rssi = int(getattr(m, 'rssi', 255) or 255)
            self.rc_pub.publish(rc)

    def publish_json(self, mtype, m):
        now = time.time()
        topic = '/beeware/mavlink/' + mtype.lower()
        entry = self.pubs.get(topic)
        if entry is None:
            pub = self.create_publisher(String, topic, self.qos_data)
            entry = [pub, 0.0]
            self.pubs[topic] = entry
        if self.topic_hz_cap > 0 and (now - entry[1]) < (1.0 / self.topic_hz_cap):
            return  # limite de débit par topic
        entry[1] = now
        msg = String()
        msg.data = json.dumps(m.to_dict(), default=_json_default)
        entry[0].publish(msg)

    # ---------- Flux sortant ----------

    def send_heartbeat(self):
        try:
            self.io.send_heartbeat()
        except Exception as e:  # pragma: no cover
            self.get_logger().warn(f"Envoi heartbeat impossible : {e}")

    def request_streams_once(self):
        """Demande une fois à la Pixhawk chaque stream de `request_streams`."""
        if self._streams_requested:
            return
        sent = 0
        for item in self.request_streams.split(','):
            item = item.strip()
            if not item or ':' not in item:
                continue
            name, hz = item.rsplit(':', 1)
            try:
                self.io.send_set_message_interval(self.target_system, name, float(hz))
                sent += 1
            except KeyError:
                self.get_logger().warn(f"Stream MAVLink inconnu ignoré : {name}")
        self._streams_requested = True
        self.get_logger().info(f"{sent} streams MAVLink demandés à la Pixhawk "
                               f"(target_system={self.target_system})")

    def on_tx_command(self, msg):
        """Exécute une commande JSON reçue sur /beeware/link/tx.
        Formats : {"cmd":"arm"} {"cmd":"disarm"} {"cmd":"mode","mode":"offboard"}
                  {"cmd":"stream","message":"ATTITUDE","hz":30}"""
        try:
            cmd = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn(f"Commande JSON invalide : {msg.data!r}")
            return
        name = str(cmd.get('cmd', '')).lower()
        try:
            if name == 'arm':
                self.io.send_arm(self.target_system, True)
            elif name == 'disarm':
                self.io.send_arm(self.target_system, False)
            elif name == 'mode':
                self.io.send_set_mode(self.target_system, str(cmd.get('mode', '')))
            elif name == 'stream':
                self.io.send_set_message_interval(self.target_system,
                                                  str(cmd.get('message', '')),
                                                  float(cmd.get('hz', 0)))
            else:
                self.get_logger().warn(f"Commande inconnue : {name!r} "
                                       "(arm|disarm|mode|stream)")
                return
            self.get_logger().info(f"Commande MAVLink envoyée : {msg.data}")
        except Exception as e:
            self.get_logger().error(f"Échec de la commande {msg.data!r} : {e}")

    # ---------- Supervision ----------

    def publish_status(self):
        now = time.time()
        elapsed = max(now - self.start_time, 1e-3)
        total = sum(self.msg_counts.values())
        status = {
            'url': self.url,
            'target_system': self.target_system,
            'rx_bytes': self.rx_bytes,
            'rx_bytes_per_s': round(self.rx_bytes / elapsed, 1),
            'total_messages': total,
            'messages_per_s': round(total / elapsed, 1),
            'message_types': len(self.msg_counts),
            'topics': sorted(self.pubs.keys()),
        }
        msg = String()
        msg.data = json.dumps(status)
        self.status_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MavlinkBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.io.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
