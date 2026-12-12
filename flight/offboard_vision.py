# flight/offboard_vision.py — OFFBOARD en intérieur grâce à l'ArUco (remplace le GPS)
#  - envoie VISION_POSITION_ESTIMATE à 30 Hz (position déduite du marqueur)
#  - envoie les setpoints OFFBOARD à 30 Hz (hover sur la position courante)
#  - attend le passage en OFFBOARD via le switch RC (canal 4), sans timeout
#  - à chaque entrée en OFFBOARD, la cible est figée ; retour manuel = nouvelle cible au prochain passage
import os
import sys
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'vision'))
from aruco import ArucoPose

import numpy as np
from pymavlink import mavutil
from picamera2 import Picamera2

PORT = '/dev/ttyAMA0'
BAUD = 921600
RATE_HZ = 30
MAV_FRAME_LOCAL_NED = 1
TYPE_MASK = 0xFF8
OFFBOARD = 6 << 16

conn = mavutil.mavlink_connection(PORT, baud=BAUD)
conn.mav.heartbeat_send(18, 8, 0, 0, 4, 3)
hb = conn.wait_heartbeat(timeout=10)
print(f'Heartbeat Pixhawk: sysid={hb.get_srcSystem()} compid={hb.get_srcComponent()}', flush=True)

# caméra + détecteur ArUco
W, H = 1440, 1080
picam2 = Picamera2()
cfg = picam2.create_video_configuration(main={"size": (W, H), "format": "YUV420"})
picam2.configure(cfg)
picam2.start()
aruco = ArucoPose(W, H)

# cible de hover : position courante (lue au démarrage, re-figée à chaque OFFBOARD)
cible = None
stop = threading.Event()

def wait_msg(type_, timeout=10):
    t0 = time.time()
    while time.time() - t0 < timeout:
        m = conn.recv_match(blocking=True, timeout=1)
        if m is not None and m.get_type() == type_:
            return m
    return None

pos = wait_msg('LOCAL_POSITION_NED')
if pos is None:
    raise SystemExit('ERREUR: pas de LOCAL_POSITION_NED')
cible = [pos.x, pos.y, pos.z]

# thread setpoints 30 Hz (toujours actif, même en manuel : PX4 exige le stream AVANT le OFFBOARD)
def stream():
    periode = 1.0 / RATE_HZ
    t_next = time.time()
    while not stop.is_set():
        if cible is not None:
            t_ms = int(time.time() * 1000) & 0xFFFFFFFF
            conn.mav.set_position_target_local_ned_send(
                t_ms, conn.target_system, conn.target_component,
                MAV_FRAME_LOCAL_NED, TYPE_MASK,
                cible[0], cible[1], cible[2], 0, 0, 0, 0, 0, 0, 0, 0)
        t_next += periode
        time.sleep(max(0.0, t_next - time.time()))

threading.Thread(target=stream, daemon=True).start()
print(f'Stream setpoints {RATE_HZ} Hz actif + vision ArUco. Bascule le switch RC en OFFBOARD.', flush=True)

# boucle principale : vision à 30 Hz + surveillance des modes
periode = 1.0 / RATE_HZ
in_offboard = False
n = 0
try:
    while True:
        t0 = time.time()
        # --- vision : position ArUco -> PX4 ---
        buf = picam2.capture_array()
        gray = buf[:H]
        res = aruco.detect(gray)
        if res is not None:
            id_, tvec, rvec = res
            pos_ned = (-float(tvec[2]), -float(tvec[0]), -float(tvec[1]))
            conn.mav.vision_position_estimate_send(int(time.time() * 1e6),
                                                     pos_ned[0], pos_ned[1], pos_ned[2],
                                                     0.0, 0.0, 0.0)
            n += 1
            if n % 30 == 0:
                print(f'ArUco id={id_} pos_NED=({pos_ned[0]:.2f},{pos_ned[1]:.2f},{pos_ned[2]:.2f})', flush=True)
        # --- réception : heartbeat (mode) + position (cible en manuel) ---
        m = conn.recv_match(blocking=False)
        if m is not None:
            if m.get_type() == 'HEARTBEAT':
                if m.custom_mode == OFFBOARD and not in_offboard:
                    in_offboard = True
                    print(f'✓ OFFBOARD — hover figé sur x={cible[0]:.2f} y={cible[1]:.2f} z={cible[2]:.2f}', flush=True)
                elif m.custom_mode != OFFBOARD and in_offboard:
                    in_offboard = False
                    print('→ mode manuel : nouvelle cible au prochain OFFBOARD', flush=True)
            elif m.get_type() == 'LOCAL_POSITION_NED' and not in_offboard:
                cible = [m.x, m.y, m.z]   # en manuel : la cible suit la position
        dt = time.time() - t0
        time.sleep(max(0.0, periode - dt))
except KeyboardInterrupt:
    print('Ctrl+C')
finally:
    stop.set()
    picam2.stop()
    print('Arrêt.')
