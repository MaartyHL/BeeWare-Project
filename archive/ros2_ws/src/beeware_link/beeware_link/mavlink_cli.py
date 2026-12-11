#!/usr/bin/env python3
"""
BeeWare Project - outil en ligne de commande pour envoyer des commandes MAVLink
à la Pixhawk, VIA le pont (mavlink_bridge_node doit tourner).

Usage (la commande est publiée sur /beeware/link/tx, le pont l'envoie à la Pixhawk) :
  ros2 run beeware_link mavlink_cli -- arm
  ros2 run beeware_link mavlink_cli -- disarm
  ros2 run beeware_link mavlink_cli -- mode offboard     # offboard|stabilized|manual|posctl|altctl|hold|rtl|land|mission|takeoff
  ros2 run beeware_link mavlink_cli -- stream ATTITUDE 30 # demande un stream à 30 Hz
"""

import json
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from std_msgs.msg import String


def build_command(argv):
    """Construit le JSON de commande à partir des arguments CLI."""
    args = [a for a in argv if a != '--']
    if not args or args[0] in ('-h', '--help', 'help'):
        return None
    cmd = args[0].lower()
    if cmd in ('arm', 'disarm'):
        return {'cmd': cmd}
    if cmd == 'mode' and len(args) >= 2:
        return {'cmd': 'mode', 'mode': args[1].lower()}
    if cmd == 'stream' and len(args) >= 3:
        return {'cmd': 'stream', 'message': args[1].upper(), 'hz': float(args[2])}
    return None


def main(args=None):
    payload = build_command(sys.argv[1:])
    if payload is None:
        print(__doc__)
        return
    rclpy.init(args=args)
    node = Node('mavlink_cli')
    qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                     history=HistoryPolicy.KEEP_LAST, depth=1)
    pub = node.create_publisher(String, '/beeware/link/tx', qos)
    msg = String()
    msg.data = json.dumps(payload)
    # On publie plusieurs fois pour être sûr que le pont (abonné) le reçoive.
    end = time.time() + 1.5
    while time.time() < end and rclpy.ok():
        pub.publish(msg)
        rclpy.spin_once(node, timeout_sec=0.2)
    print(f"Commande envoyée au pont MAVLink : {msg.data}")
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
