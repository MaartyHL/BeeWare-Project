#!/usr/bin/env python3
"""
BeeWare Project - Pont vision : UDP (détecteur caméra, Python système) -> ROS 2.

Le détecteur ArUco (aruco_detector.py) tourne avec le Python système à cause
de picamera2 ; il envoie ses résultats en UDP sur localhost. Ce nœud ROS les
republie proprement :

  - 127.0.0.1:9876 (JSON)  -> /beeware/vision/aruco_target  (beeware_msgs/ArucoTarget)
  - 127.0.0.1:9877 (JPEG)  -> /beeware/camera/image_compressed (sensor_msgs/CompressedImage)

L'image ROS peut être vue avec :  ros2 run image_tools showimage
(ou enregistrée avec ros2 bag record /beeware/camera/image_compressed).
"""

import json
import socket

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from sensor_msgs.msg import CompressedImage
from beeware_msgs.msg import ArucoTarget


class VisionBridgeNode(Node):
    def __init__(self):
        super().__init__('vision_bridge_node')

        self.declare_parameter('udp_target_port', 9876)
        self.declare_parameter('udp_image_port', 9877)
        self.declare_parameter('target_topic', '/beeware/vision/aruco_target')
        self.declare_parameter('image_topic', '/beeware/camera/image_compressed')

        p = lambda name: self.get_parameter(name).value
        self.target_topic = str(p('target_topic'))
        self.image_topic = str(p('image_topic'))

        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST, depth=5)
        qos_img = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=5)
        self.target_pub = self.create_publisher(ArucoTarget, self.target_topic, qos)
        self.image_pub = self.create_publisher(CompressedImage, self.image_topic, qos_img)

        self.sock_target = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock_target.bind(('0.0.0.0', int(p('udp_target_port'))))
        self.sock_target.setblocking(False)
        self.sock_image = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock_image.bind(('0.0.0.0', int(p('udp_image_port'))))
        self.sock_image.setblocking(False)

        self.create_timer(1.0 / 200.0, self.poll)
        self.get_logger().info(
            f"Pont vision prêt : UDP:{p('udp_target_port')} -> {self.target_topic}, "
            f"UDP:{p('udp_image_port')} -> {self.image_topic}")

    def poll(self):
        # --- Cibles ArUco (JSON) ---
        try:
            while True:
                data, _ = self.sock_target.recvfrom(4096)
                self.handle_target(data)
        except BlockingIOError:
            pass
        # --- Images JPEG ---
        try:
            while True:
                data, _ = self.sock_image.recvfrom(65535)
                msg = CompressedImage()
                msg.header.stamp = self.get_clock().now().to_msg()
                msg.format = 'jpeg'
                msg.data = data
                self.image_pub.publish(msg)
        except BlockingIOError:
            pass

    def handle_target(self, data):
        try:
            d = json.loads(data.decode('utf-8'))
        except (json.JSONDecodeError, UnicodeDecodeError):
            return
        msg = ArucoTarget()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.visible = bool(d.get('visible', False))
        msg.id = int(d.get('id', -1))
        msg.center_x = float(d.get('center_x', 0.0))
        msg.center_y = float(d.get('center_y', 0.0))
        msg.err_x = float(d.get('err_x', 0.0))
        msg.err_y = float(d.get('err_y', 0.0))
        msg.err_x_norm = float(d.get('err_x_norm', 0.0))
        msg.err_y_norm = float(d.get('err_y_norm', 0.0))
        msg.side_px = float(d.get('side_px', 0.0))
        msg.distance_m = float(d.get('distance_m', 0.0))
        self.target_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = VisionBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
