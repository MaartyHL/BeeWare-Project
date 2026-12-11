#!/usr/bin/env python3
"""BeeWare Project - Pont simulation Gazebo Classic <-> ROS 2 embarqué.

Ce nœud rejoue, côté ROS 2, ce que fait normalement le Pixhawk (PX4 + uXRCE-DDS)
et la caméra réelle, pour que flight_controller_node et la logique de suivi
ArUco tournent SANS matériel :

  - souscrit /fmu/in/vehicle_rates_setpoint (px4_msgs/VehicleRatesSetpoint)
    et mélange roll/pitch/yaw/thrust en 4 commandes moteurs 0..1 publiées sur
    /beeware_sim/motor_<i>/command (consommées par le plugin Gazebo) ;
  - convertit l'odométrie Gazebo (ENU) en topics PX4 /fmu/out/* (NED) :
    vehicle_local_position, vehicle_attitude, vehicle_angular_velocity,
    vehicle_status (simulé ARMED + OFFBOARD) ;
  - détecte le marqueur ArUco DICT_4X4_50 sur /beeware_sim/camera/image_raw
    et publie beeware_msgs/ArucoTarget sur /beeware/vision/aruco_target
    (+ l'image compressée sur /beeware/camera/image_compressed).
"""

import math

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)

from std_msgs.msg import Float64
from sensor_msgs.msg import CompressedImage, Image
from nav_msgs.msg import Odometry
from px4_msgs.msg import (VehicleAngularVelocity, VehicleAttitude,
                          VehicleLocalPosition, VehicleRatesSetpoint,
                          VehicleStatus)
from beeware_msgs.msg import ArucoTarget

# Quaternion de conversion monde ENU (Gazebo) -> NED (PX4) : rotation de 180°
# autour de l'axe (1,1,0)/sqrt(2).
_Q_ENU_TO_NED = (math.sqrt(0.5), math.sqrt(0.5), 0.0, 0.0)  # (x, y, z, w)


def quat_mul(a, b):
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
        aw * bw - ax * bx - ay * by - az * bz,
    )


def quat_conj(q):
    return (-q[0], -q[1], -q[2], q[3])


def quat_rotate(q, v):
    """Tourne le vecteur v par le quaternion q (x, y, z, w)."""
    qv = (v[0], v[1], v[2], 0.0)
    return quat_mul(quat_mul(q, qv), quat_conj(q))[:3]


class SimBridgeNode(Node):
    def __init__(self):
        super().__init__('beeware_sim_bridge')

        # ---------- Paramètres ----------
        # fx de la caméra simu : (640/2) / tan(37.5°) ≈ 417 px (HFOV 75°)
        self.declare_parameter('focal_px', 417.0)
        self.declare_parameter('marker_size_m', 0.20)
        self.declare_parameter('marker_id', 0)
        self.declare_parameter('aruco_dict', 'DICT_4X4_50')
        self.declare_parameter('image_width', 640)
        self.declare_parameter('image_height', 480)
        # Gains du mélangeur quadricoptère (signes à inverser si le drone
        # réagit en sens inverse dans Gazebo).
        self.declare_parameter('roll_gain', 0.25)
        self.declare_parameter('pitch_gain', 0.25)
        self.declare_parameter('yaw_gain', 0.10)

        p = self.get_parameter
        self.focal_px = float(p('focal_px').value)
        self.marker_size = float(p('marker_size_m').value)
        self.marker_id = int(p('marker_id').value)
        self.img_w = int(p('image_width').value)
        self.img_h = int(p('image_height').value)
        self.k_roll = float(p('roll_gain').value)
        self.k_pitch = float(p('pitch_gain').value)
        self.k_yaw = float(p('yaw_gain').value)

        dictionary = cv2.aruco.getPredefinedDictionary(
            getattr(cv2.aruco, str(p('aruco_dict').value)))
        self.detector = cv2.aruco.ArucoDetector(
            dictionary, cv2.aruco.DetectorParameters())

        qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.VOLATILE,
                             history=HistoryPolicy.KEEP_LAST, depth=1)

        # ---------- Sorties : commandes moteurs ----------
        self.motor_pubs = [
            self.create_publisher(Float64, f'/beeware_sim/motor_{i}/command', 10)
            for i in range(4)
        ]
        # ---------- Sorties : état véhicule façon PX4 ----------
        self.pub_pos = self.create_publisher(
            VehicleLocalPosition, '/fmu/out/vehicle_local_position', qos_px4)
        self.pub_att = self.create_publisher(
            VehicleAttitude, '/fmu/out/vehicle_attitude', qos_px4)
        self.pub_rate = self.create_publisher(
            VehicleAngularVelocity, '/fmu/out/vehicle_angular_velocity', qos_px4)
        self.pub_status = self.create_publisher(
            VehicleStatus, '/fmu/out/vehicle_status', qos_px4)
        # ---------- Sorties : vision ----------
        self.pub_target = self.create_publisher(
            ArucoTarget, '/beeware/vision/aruco_target', 10)
        self.pub_img = self.create_publisher(
            CompressedImage, '/beeware/camera/image_compressed', 10)

        # ---------- Entrées ----------
        self.create_subscription(VehicleRatesSetpoint,
                                 '/fmu/in/vehicle_rates_setpoint',
                                 self.on_rates, qos_px4)
        self.create_subscription(Odometry, '/beeware_sim/odom', self.on_odom, 10)
        self.create_subscription(Image, '/beeware_sim/camera/image_raw',
                                 self.on_image, 10)

        self.status_timer = self.create_timer(0.1, self.publish_status)
        self.last_image_time = 0.0

        self.get_logger().info('Pont sim prêt : rates->moteurs, odom->/fmu/out, '
                               'caméra->ArUco (/beeware/vision/aruco_target).')

    # ------------------------------------------------------------------
    def on_rates(self, msg: VehicleRatesSetpoint):
        """Mélangeur quadricoptère X : rates body (rad/s) + poussée 0..1 -> 4 moteurs."""
        roll = msg.roll_body
        pitch = msg.pitch_body
        yaw = msg.yaw_body
        thrust = max(0.0, min(1.0, -msg.thrust_body[2]))  # thrust_body[2] < 0 = haut

        # disposition X : 0=avant-gauche(+x,+y) 1=avant-droite(-x,+y)
        #                2=arrière-droite(-x,-y) 3=arrière-gauche(+x,-y)
        sign_roll = (1.0, 1.0, -1.0, -1.0)    # roll + -> plus de poussée à gauche(+y)
        sign_pitch = (1.0, -1.0, -1.0, 1.0)   # pitch + -> plus de poussée à l'avant(+x)
        sign_yaw = (1.0, -1.0, 1.0, -1.0)     # lacet via sens de rotation des hélices

        for i in range(4):
            cmd = (thrust
                   + self.k_roll * roll * sign_roll[i]
                   + self.k_pitch * pitch * sign_pitch[i]
                   + self.k_yaw * yaw * sign_yaw[i])
            cmd = max(0.0, min(1.0, cmd))
            self.motor_pubs[i].publish(Float64(data=cmd))

    # ------------------------------------------------------------------
    def on_odom(self, msg: Odometry):
        """Convertit l'odométrie Gazebo (monde ENU, body FLU) en topics PX4 (NED, body FRD)."""
        stamp = msg.header.stamp
        t_us = int(stamp.sec * 1e6 + stamp.nanosec // 1000)

        pos_enu = msg.pose.pose.position
        vel_enu = msg.twist.twist.linear
        q_enu = msg.pose.pose.orientation  # body FLU dans monde ENU
        w_enu = msg.twist.twist.angular

        # ENU -> NED : (x,y,z)_ned = (y, x, -z)_enu
        pos_ned = (pos_enu.y, pos_enu.x, -pos_enu.z)
        vel_ned = (vel_enu.y, vel_enu.x, -vel_enu.z)

        q = (q_enu.x, q_enu.y, q_enu.z, q_enu.w)
        q_ned = quat_mul(_Q_ENU_TO_NED, q)

        # vitesse angulaire : monde ENU -> body FLU, puis FLU -> FRD (x,-y,-z)
        w_body_flu = quat_rotate(quat_conj(q), (w_enu.x, w_enu.y, w_enu.z))
        w_frd = (w_body_flu[0], -w_body_flu[1], -w_body_flu[2])

        pos_msg = VehicleLocalPosition()
        pos_msg.timestamp = t_us
        pos_msg.x, pos_msg.y, pos_msg.z = pos_ned
        pos_msg.vx, pos_msg.vy, pos_msg.vz = vel_ned
        self.pub_pos.publish(pos_msg)

        att_msg = VehicleAttitude()
        att_msg.timestamp = t_us
        att_msg.q = [float(q_ned[0]), float(q_ned[1]), float(q_ned[2]), float(q_ned[3])]
        self.pub_att.publish(att_msg)

        rate_msg = VehicleAngularVelocity()
        rate_msg.timestamp = t_us
        rate_msg.xyz = [float(w_frd[0]), float(w_frd[1]), float(w_frd[2])]
        self.pub_rate.publish(rate_msg)

    # ------------------------------------------------------------------
    def publish_status(self):
        """PX4 simulé : toujours armé et en offboard (le contrôleur publie de toute façon)."""
        msg = VehicleStatus()
        msg.timestamp = self.get_clock().now().nanoseconds // 1000
        msg.arming_state = VehicleStatus.ARMING_STATE_ARMED
        msg.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
        self.pub_status.publish(msg)

    # ------------------------------------------------------------------
    def on_image(self, msg: Image):
        now = self.get_clock().now().nanoseconds / 1e9
        if now - self.last_image_time < 0.05:  # ~20 Hz max
            return
        self.last_image_time = now

        try:
            frame = np.frombuffer(msg.data, dtype=np.uint8)
            if msg.encoding in ('rgb8', 'bgr8'):
                frame = frame.reshape(msg.height, msg.width, 3)
            elif msg.encoding == 'mono8':
                frame = frame.reshape(msg.height, msg.width)
            else:
                frame = frame.reshape(msg.height, msg.width, 3)
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY) if frame.ndim == 3 else frame
        except Exception as exc:
            self.get_logger().warn(f'Image illisible: {exc}')
            return

        corners, ids, _ = self.detector.detectMarkers(gray)
        cx, cy = msg.width / 2.0, msg.height / 2.0

        target = ArucoTarget()
        target.header.stamp = msg.header.stamp
        target.header.frame_id = msg.header.frame_id
        if ids is not None and len(ids) > 0:
            i = 0
            if self.marker_id in ids.flatten():
                i = int(np.where(ids.flatten() == self.marker_id)[0][0])
            c = corners[i][0]
            mx, my = float(np.mean(c[:, 0])), float(np.mean(c[:, 1]))
            sides = [float(np.linalg.norm(c[k] - c[(k + 1) % 4])) for k in range(4)]
            side_px = float(np.mean(sides))
            target.id = int(ids.flatten()[i])
            target.visible = True
            target.center_x, target.center_y = mx, my
            target.err_x = mx - cx
            target.err_y = my - cy
            target.err_x_norm = target.err_x / (msg.width / 2.0)
            target.err_y_norm = target.err_y / (msg.height / 2.0)
            target.side_px = side_px
            if side_px > 1.0:
                target.distance_m = self.focal_px * self.marker_size / side_px
        else:
            target.id = self.marker_id
            target.visible = False
        self.pub_target.publish(target)

        ok, buf = cv2.imencode('.jpg', frame, [cv2.IMWRITE_JPEG_QUALITY, 80])
        if ok:
            img = CompressedImage()
            img.header.stamp = msg.header.stamp
            img.header.frame_id = msg.header.frame_id
            img.format = 'jpeg'
            img.data = buf.tobytes()
            self.pub_img.publish(img)


def main(args=None):
    rclpy.init(args=args)
    node = SimBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
