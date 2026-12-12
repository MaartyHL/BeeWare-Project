# flight/logger.py — journal de vol MAVLink sur la Pi.
#  - démarre quand les moteurs sont ARMÉS, s'arrête au DÉSARMEMENT (détecté via HEARTBEAT)
#  - un fichier par vol dans ~/BeeWare-Project/logs/flight_YYYYMMDD_HHMMSS.log
#  - garde uniquement les 5 derniers logs (le 6e est supprimé)
#  - ATTENTION : un seul processus peut lire /dev/ttyAMA0 → ne pas lancer en même temps
#    que offboard_hover.py (le log y sera intégré plus tard)
import os, time, glob
from pymavlink import mavutil

PORT = '/dev/ttyAMA0'
BAUD = 921600
LOG_DIR = os.path.expanduser('~/BeeWare-Project/logs')
MAX_LOGS = 5   # nombre max de logs conservés

# sous-ensemble de messages loggués (évite les flux trop rapides type HIGHRES_IMU)
TYPES = {'HEARTBEAT', 'LOCAL_POSITION_NED', 'GLOBAL_POSITION_INT', 'ATTITUDE',
         'ATTITUDE_QUATERNION', 'BATTERY_STATUS', 'SYS_STATUS', 'GPS_RAW_INT',
         'RC_CHANNELS', 'ESTIMATOR_STATUS', 'VFR_HUD', 'DISTANCE_SENSOR'}

def rotate():
    """Supprime les logs au-delà des MAX_LOGS plus récents."""
    logs = sorted(glob.glob(os.path.join(LOG_DIR, 'flight_*.log')), key=os.path.getmtime)
    while len(logs) >= MAX_LOGS:
        os.remove(logs.pop(0))

conn = mavutil.mavlink_connection(PORT, baud=BAUD)
conn.wait_heartbeat(timeout=10)
print('Logger actif sur', PORT, '- en attente de l\'armement...', flush=True)

f = None
try:
    while True:
        m = conn.recv_match(blocking=True, timeout=1)
        if m is None:
            continue
        t = m.get_type()

        if t == 'HEARTBEAT':
            arme = bool(m.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
            if arme and f is None:
                os.makedirs(LOG_DIR, exist_ok=True)
                rotate()
                name = time.strftime('flight_%Y%m%d_%H%M%S.log')
                f = open(os.path.join(LOG_DIR, name), 'w')
                print(f'→ ARMÉ : début du log {name}', flush=True)
            elif not arme and f is not None:
                f.close()
                f = None
                print('→ DÉSARMÉ : log fermé', flush=True)

        if f is not None and t in TYPES:
            f.write(f'{time.time():.3f} {m}\n')
            if t == 'HEARTBEAT':   # flush fréquent pour ne rien perdre en cas de crash
                f.flush()
except KeyboardInterrupt:
    print('Arrêt demandé (Ctrl+C)')
finally:
    if f is not None:
        f.close()
    print('Logger arrêté.')
