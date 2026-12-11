#!/usr/bin/env python3
"""
BeeWare Project - Dashboard temps réel : toutes les données du drone en UN topic JSON.

Souscrit à tous les topics intéressants (pont MAVLink /beeware/mavlink/*, RC,
vision ArUco, contrôle, mode) et publie un résumé propre et organisé sur :

    /beeware/dashboard   (std_msgs/String, JSON, 5 Hz)

À surveiller en SSH depuis n'importe où :
    ros2 topic echo /beeware/dashboard
    ros2 topic echo /beeware/dashboard --once   # un seul snapshot
    ros2 topic hz /beeware/dashboard

Usage : ros2 run beeware_link dashboard_node
(ou lancé automatiquement par beeware_bringup/beeaware.launch.py)
"""

import json
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from std_msgs.msg import String
from beeware_msgs.msg import ArucoTarget


def _parse_json(data):
    """Parse un std_msgs/String JSON en dict (tolérant)."""
    try:
        d = json.loads(data)
        return d if isinstance(d, dict) else {}
    except (json.JSONDecodeError, TypeError):
        return {}


class DashboardNode(Node):
    def __init__(self):
        super().__init__('dashboard_node')

        self.declare_parameter('hz', 5.0)
        self.hz = float(self.get_parameter('hz').value)

        # Dernières valeurs reçues (dict JSON ou champs extraits)
        self.d = {
            'mode': None,            # /beeware/mode
            'control': {},           # /beeware/control/debug (déjà JSON)
            'link': {},              # /beeware/link/status
            'rc': {},                # /beeware/mavlink/rc_channels
            'heartbeat': {},         # /beeware/mavlink/heartbeat
            'sys_status': {},        # /beeware/mavlink/sys_status
            'battery': {},           # /beeware/mavlink/battery_status
            'gps': {},               # /beeware/mavlink/gps_raw_int
            'vfr_hud': {},           # /beeware/mavlink/vfr_hud
            'local_pos': {},         # /beeware/mavlink/local_position_ned
            'attitude': {},          # /beeware/mavlink/attitude
            'aruco': None,           # /beeware/vision/aruco_target (typé)
        }
        self.last_rx = {}

        qos_data = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                              history=HistoryPolicy.KEEP_LAST, depth=5)
        qos_rel = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             history=HistoryPolicy.KEEP_LAST, depth=5)

        def sub_json(topic, key):
            def cb(msg):
                self.d[key] = _parse_json(msg.data)
                self.last_rx[key] = time.time()
            self.create_subscription(String, topic, cb, qos_data)

        # /beeware/mode est une String simple ("manual"), pas du JSON
        def cb_mode(msg):
            self.d['mode_raw'] = msg.data
            self.last_rx['mode'] = time.time()
        self.create_subscription(String, '/beeware/mode', cb_mode, qos_rel)

        sub_json('/beeware/control/debug', 'control')
        sub_json('/beeware/link/status', 'link')
        sub_json('/beeware/mavlink/rc_channels', 'rc')
        sub_json('/beeware/mavlink/heartbeat', 'heartbeat')
        sub_json('/beeware/mavlink/sys_status', 'sys_status')
        sub_json('/beeware/mavlink/battery_status', 'battery')
        sub_json('/beeware/mavlink/gps_raw_int', 'gps')
        sub_json('/beeware/mavlink/vfr_hud', 'vfr_hud')
        sub_json('/beeware/mavlink/local_position_ned', 'local_pos')
        sub_json('/beeware/mavlink/attitude', 'attitude')

        self.create_subscription(ArucoTarget, '/beeware/vision/aruco_target',
                                 self.on_aruco, qos_rel)

        self.pub = self.create_publisher(String, '/beeware/dashboard', 10)
        self.create_timer(1.0 / self.hz, self.publish_dashboard)
        self.get_logger().info(
            f"Dashboard prêt sur /beeware/dashboard ({self.hz} Hz) — "
            "voir en SSH : ros2 topic echo /beeware/dashboard")

    def on_aruco(self, msg):
        self.d['aruco'] = {
            'visible': bool(msg.visible), 'id': int(msg.id),
            'dist_m': round(msg.distance_m, 2),
            'err_x_norm': round(msg.err_x_norm, 3),
            'err_y_norm': round(msg.err_y_norm, 3),
            'side_px': round(msg.side_px, 1),
        }
        self.last_rx['aruco'] = time.time()

    def publish_dashboard(self):
        now = time.time()
        hb = self.d.get('heartbeat') or {}
        bat = self.d.get('battery') or {}
        gps = self.d.get('gps') or {}
        hud = self.d.get('vfr_hud') or {}
        lp = self.d.get('local_pos') or {}
        att = self.d.get('attitude') or {}
        rc = self.d.get('rc') or {}
        ctl = self.d.get('control') or {}
        link = self.d.get('link') or {}
        mode_raw = self.d.get('mode_raw')

        # Âge des données (pour détecter un capteur mort)
        age = {k: round(now - t, 1) for k, t in self.last_rx.items() if t}

        dash = {
            't': round(now, 1),
            'mode': mode_raw if isinstance(mode_raw, str) else (ctl.get('mode') or '?'),
            'px4': {
                'custom_mode': hb.get('custom_mode'),
                'base_mode': hb.get('base_mode'),
                'armed': ctl.get('armed'),
                'offboard': ctl.get('offboard'),
            },
            'battery': {
                'V': round((bat.get('voltages', [0])[0] or 0) / 1000.0, 2)
                     if bat.get('voltages') else None,
                'A': round((bat.get('current_battery') or 0) / 100.0, 2)
                     if bat.get('current_battery') is not None else None,
                'remaining_pct': bat.get('battery_remaining'),
            },
            'gps': {
                'fix': gps.get('fix_type'),
                'sat': gps.get('satellites_visible'),
                'lat': round((gps.get('lat') or 0) / 1e7, 6) if gps.get('lat') else None,
                'lon': round((gps.get('lon') or 0) / 1e7, 6) if gps.get('lon') else None,
                'alt_m': round((gps.get('alt') or 0) / 1000.0, 1) if gps.get('alt') else None,
            },
            'hud': {
                'hdg': hud.get('heading'),
                'groundspeed_mps': round(hud.get('groundspeed') or 0, 2),
                'airspeed_mps': round(hud.get('airspeed') or 0, 2),
                'alt_m': round(hud.get('alt') or 0, 1),
                'throttle_pct': round((hud.get('throttle') or 0) * 100, 1),
            },
            'local_pos': {
                'x': round(lp.get('x') or 0, 2), 'y': round(lp.get('y') or 0, 2),
                'z': round(lp.get('z') or 0, 2),
                'vx': round(lp.get('vx') or 0, 2), 'vy': round(lp.get('vy') or 0, 2),
                'vz': round(lp.get('vz') or 0, 2),
                'xy_valid': lp.get('xy_valid'), 'z_valid': lp.get('z_valid'),
            },
            'attitude_rad': {
                'roll': round(att.get('roll') or 0, 3),
                'pitch': round(att.get('pitch') or 0, 3),
                'yaw': round(att.get('yaw') or 0, 3),
            },
            'rc': {
                'channels': [rc.get(f'chan{i}_raw') for i in range(1, 9)],
                'rssi': rc.get('rssi'),
            },
            'control': ctl,
            'aruco': self.d.get('aruco'),
            'link': {
                'rx_bytes_per_s': link.get('rx_bytes_per_s'),
                'messages_per_s': link.get('messages_per_s'),
                'message_types': link.get('message_types'),
            },
            'age_s': age,
        }
        msg = String()
        msg.data = json.dumps(dash, default=str)
        self.pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DashboardNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
