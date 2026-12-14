# flight/main.py — programme principal BeeWare (démarré au boot de la Pi, ex: service systemd)
# Un seul processus owns /dev/ttyAMA0 et la caméra :
#   - lien MAVLink (heartbeat onboard, réception, setpoints OFFBOARD 30 Hz)
#   - vision ArUco : pose 3D -> VISION_POSITION_ESTIMATE (remplace le GPS en intérieur)
#   - stream vidéo annoté sur http://172.20.10.6:8000/
#   - logs : messages MAVLink + événements Python, un fichier par vol, 5 derniers conservés
#   - mode : MANUEL (pilote RC) / OFFBOARD (switch RC canal 4) -> hover ou suivi ArUco
#   - la Pi ne touche JAMAIS à l'armement (le pilote arme/désarme en manuel)
import math
import os
import sys
import glob
import threading
import time

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'vision'))
from aruco import ArucoPose

import cv2
import numpy as np
from pymavlink import mavutil
from picamera2 import Picamera2
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

# ---------------- config (tous les réglages ici) ----------------
PORT = '/dev/ttyAMA0'
BAUD = 921600
RATE_HZ = 30                 # setpoints + vision
STREAM_PORT = 8000
LOG_DIR = os.path.expanduser('~/BeeWare-Project/logs')
MAX_LOGS = 5
MAV_FRAME_LOCAL_NED = 1
TYPE_MASK = 0xFF8            # setpoints en position (x,y,z)
OFFBOARD = 6 << 16           # custom_mode PX4
TRACK_DIST_M = 2.0           # distance de suivi de l'ArUco (m) — utilisé quand marqueur visible en OFFBOARD
TARGET_ID = None             # id ArUco attendu (None = tous) — ex: 0
MAX_DETECT_DIST = 4.0        # rejette les détections fantômes au-delà de cette distance (m)
# on loggue TOUS les messages MAVLink sauf le flux IMU brut (trop verbeux)
LOG_SKIP_TYPES = {'HIGHRES_IMU'}

# ---------------- état partagé ----------------
lock = threading.Lock()
cible = None                 # setpoint de position courant (OFFBOARD)
in_offboard = False
frame_jpeg = None            # dernière image annotée (stream)
log_f = None                 # fichier de log courant (None = désarmé)
gps_fix = 0                  # fix_type GPS (0 = pas de fix)
last_pos = [0.0, 0.0, 0.0]   # dernière LOCAL_POSITION_NED reçue
aruco_visible = False        # marqueur actuellement visible ?
last_mode = -1               # dernier custom_mode vu (pour log des changements)
last_arme = False
last_status_s = [-1]         # pour le log de statut 1 Hz
last_rc = {}                 # dernières valeurs des voies RC (détection du switch)
last_yaw = 0.0               # cap du drone (rad, lu dans ATTITUDE)
last_tvec = None             # dernière pose ArUco (tvec) détectée

# ---------------- MAVLink ----------------
conn = mavutil.mavlink_connection(PORT, baud=BAUD)
conn.mav.heartbeat_send(18, 8, 0, 0, 4, 3)
hb = conn.wait_heartbeat(timeout=10)
print(f'[main] Heartbeat Pixhawk sysid={hb.get_srcSystem()} compid={hb.get_srcComponent()}', flush=True)

def log_line(s):
    """Écrit dans le log de vol + stdout."""
    print(s, flush=True)
    with lock:
        if log_f is not None:
            log_f.write(f'{time.time():.3f} [pi] {s}\n')
            log_f.flush()

def rotate_logs():
    logs = sorted(glob.glob(os.path.join(LOG_DIR, 'flight_*.log')), key=os.path.getmtime)
    while len(logs) >= MAX_LOGS:
        os.remove(logs.pop(0))

def open_log():
    global log_f
    os.makedirs(LOG_DIR, exist_ok=True)
    rotate_logs()
    name = time.strftime('flight_%Y%m%d_%H%M%S.log')
    log_f = open(os.path.join(LOG_DIR, name), 'w')
    log_line(f'--- DÉBUT LOG {name} ---')

def close_log():
    global log_f
    if log_f is not None:
        log_line('--- FIN LOG (désarmé) ---')
        log_f.close()
        log_f = None

# thread setpoints 30 Hz (stream actif dès le départ : PX4 exige des setpoints AVANT OFFBOARD)
stop = threading.Event()
def stream_setpoints():
    periode = 1.0 / RATE_HZ
    t_next = time.time()
    n = 0
    while not stop.is_set():
        try:
            with lock:
                c = list(cible) if cible is not None else None
            if c is not None:
                t_ms = int(time.time() * 1000) & 0xFFFFFFFF
                conn.mav.set_position_target_local_ned_send(
                    t_ms, conn.target_system, conn.target_component,
                    MAV_FRAME_LOCAL_NED, TYPE_MASK, c[0], c[1], c[2], 0, 0, 0, 0, 0, 0, 0, 0)
                n += 1
                if n % 60 == 0:
                    log_line(f'[main] {n} setpoints envoyés (cible x={c[0]:.2f} y={c[1]:.2f} z={c[2]:.2f})')
        except Exception as e:
            log_line(f'[main] ERREUR stream setpoints: {e!r} — on continue')
        t_next += periode
        time.sleep(max(0.0, t_next - time.time()))

threading.Thread(target=stream_setpoints, daemon=True).start()

# ---------------- caméra + ArUco ----------------
W, H = 1440, 1080
picam2 = None
for tentative in range(3):   # la caméra peut être occupée par un autre process
    try:
        picam2 = Picamera2()
        break
    except RuntimeError as e:
        print(f'[main] caméra occupée (tentative {tentative+1}/3): {e}', flush=True)
        time.sleep(2)
if picam2 is None:
    raise SystemExit('ERREUR: caméra indisponible — un autre process l\'utilise ? (pgrep -af python3)')
cfg = picam2.create_video_configuration(main={"size": (W, H), "format": "YUV420"})
picam2.configure(cfg)
picam2.start()
aruco = ArucoPose(W, H)

# ---------------- stream HTTP ----------------
PAGE = b"""<!DOCTYPE html><html><head><meta charset="utf-8"><title>BeeWare</title>
<style>body{margin:0;background:#111}img{width:100vw;height:100vh;object-fit:contain}</style>
</head><body><img id="f" src="/frame.jpg">
<script>setInterval(()=>{document.getElementById('f').src='/frame.jpg?t='+Date.now()},80)</script>
</body></html>"""

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.startswith('/frame.jpg'):
            with lock:
                data = frame_jpeg
            if data:
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.send_header('Cache-Control', 'no-store')
                self.end_headers()
                self.wfile.write(data)
        else:
            self.send_response(200)
            self.send_header('Content-Type', 'text/html')
            self.end_headers()
            self.wfile.write(PAGE)
    def log_message(self, *a):
        pass

threading.Thread(target=lambda: ThreadingHTTPServer(('0.0.0.0', STREAM_PORT), Handler).serve_forever(), daemon=True).start()

# ---------------- boucle principale ----------------
def main_loop():
    global cible, in_offboard, frame_jpeg, gps_fix, last_pos, aruco_visible, last_mode, last_arme, last_yaw, last_tvec, last_rc
    periode = 1.0 / RATE_HZ
    n = 0
    pos0 = None
    # position initiale pour le stream de setpoints
    t0 = time.time()
    while pos0 is None and time.time() - t0 < 10:
        m = conn.recv_match(blocking=True, timeout=1)
        if m is not None and m.get_type() == 'LOCAL_POSITION_NED':
            pos0 = m
    with lock:
        cible = [pos0.x, pos0.y, pos0.z] if pos0 is not None else [0.0, 0.0, 0.0]
    log_line(f'[main] stream {RATE_HZ} Hz actif, stream vidéo :{STREAM_PORT}, attente OFFBOARD (switch RC)')
    open_log()   # le log démarre au lancement de main.py (pas seulement à l'armement)

    while not stop.is_set():
        t_loop = time.time()
        # --- caméra : détection + pose + stream + position vision ---
        buf = picam2.capture_array()
        gray = buf[:H]
        vis = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        aruco.draw(vis, gray)
        res = aruco.detect(gray)
        with lock:
            small = cv2.resize(vis, (640, 480))
            ok, jpg = cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, 60])
            frame_jpeg = jpg.tobytes()
        if res is not None:
            id_, tvec, rvec = res
            tx, ty, tz = float(tvec[0]), float(tvec[1]), float(tvec[2])
            # filtre anti faux positifs : mauvais id ou distance absurde
            if (TARGET_ID is not None and id_ != TARGET_ID) or tz > MAX_DETECT_DIST or tz <= 0:
                aruco_visible = False
                res = None
        if res is not None:
            aruco_visible = True
            last_tvec = (tx, ty, tz)
            # position vision UNIQUEMENT si pas de GPS fiable (sinon GPS prioritaire dehors)
            if gps_fix < 3:
                conn.mav.vision_position_estimate_send(int(time.time() * 1e6),
                                                         -tz, -tx, 0.0, 0, 0, 0)
            n += 1
            if n % 15 == 0:   # log vision ~2 Hz : détection + coordonnées + cible
                with lock:
                    c = list(cible) if cible else [0, 0, 0]
                log_line(f'[vision] ArUco id={id_} tvec=({tx:.2f},{ty:.2f},{tz:.2f}) '
                         f'gps_fix={gps_fix} offboard={in_offboard} cible=({c[0]:.2f},{c[1]:.2f},{c[2]:.2f})')
        else:
            aruco_visible = False

        # --- réception MAVLink ---
        m = conn.recv_match(blocking=False)
        if m is not None:
            t = m.get_type()
            if t not in LOG_SKIP_TYPES:
                with lock:
                    if log_f is not None:
                        log_f.write(f'{time.time():.3f} [mav] {m}\n')
            if t == 'GPS_RAW_INT':
                if m.fix_type != gps_fix:
                    log_line(f'[mav] GPS fix_type={m.fix_type} sats={m.satellites_visible}')
                gps_fix = m.fix_type
            elif t == 'RC_CHANNELS':
                # log chaque changement de voie RC (pour identifier le switch OFFBOARD)
                for i in range(1, 19):
                    v = getattr(m, f'chan{i}_raw', 0)
                    if last_rc.get(i) is not None and abs(v - last_rc[i]) > 30:
                        log_line(f'[mav] RC voie {i}: {last_rc[i]} -> {v}')
                    last_rc[i] = v
            elif t == 'HEARTBEAT':
                arme = bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                if arme and not last_arme:
                    log_line('[mav] ARMÉ')
                elif not arme and last_arme:
                    log_line('[mav] DÉSARMÉ')
                # log à chaque changement de mode ou d'armement
                if m.custom_mode != last_mode or arme != last_arme:
                    log_line(f'[mav] mode={m.custom_mode} (offboard={OFFBOARD}) armé={arme} gps_fix={gps_fix}')
                last_mode = m.custom_mode
                last_arme = arme
                if m.custom_mode == OFFBOARD and not in_offboard:
                    in_offboard = True
                    with lock:
                        c = list(cible)
                    log_line(f'[mav] OFFBOARD — hover figé x={c[0]:.2f} y={c[1]:.2f} z={c[2]:.2f}')
                elif m.custom_mode != OFFBOARD and in_offboard:
                    in_offboard = False
                    log_line('[mav] retour manuel — nouvelle cible au prochain OFFBOARD')
            elif t == 'ATTITUDE':
                last_yaw = m.yaw
            elif t == 'LOCAL_POSITION_NED':
                with lock:
                    last_pos = [m.x, m.y, m.z]
                    if not in_offboard:
                        cible = [m.x, m.y, m.z]   # en manuel : la cible suit la position
                    elif aruco_visible and last_tvec is not None:
                        # SUIVI : recentrer le marqueur à TRACK_DIST_M.
                        # décalage à corriger en repère drone : avancer de (tz - D), aller à droite de tx
                        tx, tz = last_tvec[0], last_tvec[2]
                        dx_body = tz - TRACK_DIST_M     # avance si le marqueur est plus loin que D
                        dy_body = tx                     # décale latéralement pour centrer
                        # rotation corps -> NED avec le cap
                        ned_dx = math.cos(last_yaw) * dx_body + math.sin(last_yaw) * dy_body
                        ned_dy = -math.sin(last_yaw) * dx_body + math.cos(last_yaw) * dy_body
                        cible = [m.x + ned_dx, m.y + ned_dy, m.z]
                    # sinon (OFFBOARD sans marqueur) : on garde la cible figée = hover

        # statut 1 Hz même sans événement : mode, armé, gps, aruco, position, cible
        if int(t_loop) != last_status_s[0]:
            last_status_s[0] = int(t_loop)
            with lock:
                p = list(last_pos)
                c = list(cible) if cible else [0, 0, 0]
            tv = last_tvec if last_tvec is not None else (0, 0, 0)
            log_line(f'[main] statut: mode={last_mode} offboard={in_offboard} armé={last_arme} '
                     f'gps_fix={gps_fix} aruco={aruco_visible} tvec=({tv[0]:.2f},{tv[1]:.2f},{tv[2]:.2f}) '
                     f'pos=({p[0]:.2f},{p[1]:.2f},{p[2]:.2f}) cible=({c[0]:.2f},{c[1]:.2f},{c[2]:.2f})')
        dt = time.time() - t_loop
        time.sleep(max(0.0, periode - dt))

try:
    main_loop()
except KeyboardInterrupt:
    log_line('[main] Ctrl+C')
finally:
    stop.set()
    close_log()
    picam2.stop()
    log_line('[main] arrêté')
