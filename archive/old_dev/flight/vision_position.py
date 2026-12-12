# flight/vision_position.py — envoie la position "vision" (ArUco) à PX4 pour remplacer le GPS indoor
# Test : lancer ce script, mettre le marqueur devant la caméra, et regarder dans QGC que
#       l'estimation de position devient VALIDE (alors OFFBOARD sera accepté en intérieur).
# Prérequis PX4 (QGC) : EKF2_EV_CTRL avec bits position horizontale+verticale activés (ex: 12),
#                       la source "external vision" est alors fusionnée par l'EKF2.
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'vision'))
from aruco import ArucoPose

import cv2  # noqa: F401  (chargé via aruco, gardé pour clareté)
import numpy as np
from pymavlink import mavutil
from picamera2 import Picamera2

PORT = '/dev/ttyAMA0'
BAUD = 921600
RATE_HZ = 30

conn = mavutil.mavlink_connection(PORT, baud=BAUD)
conn.mav.heartbeat_send(18, 8, 0, 0, 4, 3)
hb = conn.wait_heartbeat(timeout=10)
print(f'Heartbeat Pixhawk: sysid={hb.get_srcSystem()} compid={hb.get_srcComponent()}', flush=True)

W, H = 1440, 1080
picam2 = Picamera2()
cfg = picam2.create_video_configuration(main={"size": (W, H), "format": "YUV420"})
picam2.configure(cfg)
picam2.start()
aruco = ArucoPose(W, H)
print('Vision position envoyée à PX4 à', RATE_HZ, 'Hz. Ctrl+C pour quitter.', flush=True)

periode = 1.0 / RATE_HZ
n = 0
try:
    while True:
        t0 = time.time()
        buf = picam2.capture_array()
        gray = buf[:H]
        res = aruco.detect(gray)
        if res is not None:
            id_, tvec, rvec = res
            # marqueur dans repère caméra (x=droite, y=bas, z=avant)
            # -> position du DRONE dans le repère NED dont l'origine est le marqueur :
            #    pos = (-z, -x, -y)
            pos = (-float(tvec[2]), -float(tvec[0]), -float(tvec[1]))
            t_us = int(time.time() * 1e6)
            conn.mav.vision_position_estimate_send(t_us, pos[0], pos[1], pos[2], 0.0, 0.0, 0.0)
            n += 1
            if n % 30 == 0:
                print(f'ArUco id={id_}  pos_drone_NED=({pos[0]:.2f},{pos[1]:.2f},{pos[2]:.2f})  '
                      f'tvec=({tvec[0]:.2f},{tvec[1]:.2f},{tvec[2]:.2f})', flush=True)
        dt = time.time() - t0
        time.sleep(max(0.0, periode - dt))
except KeyboardInterrupt:
    print('Arrêt (Ctrl+C)')
finally:
    picam2.stop()
    print('Caméra arrêtée.')
