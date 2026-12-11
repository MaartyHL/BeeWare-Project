# flight/offboard_hover.py — hover infini en OFFBOARD.
# Prérequis : le drone est DÉJÀ ARMÉ et EN L'AIR en mode manuel (pilote).
# La Pi ne touche JAMAIS à l'armement (désarmer en l'air = crash).
# Déroulement : lancer ce script (stream 30 Hz) → pilote bascule le switch RC en OFFBOARD
#               → hover infini → pilote rebascule en manuel → le script s'arrête seul.
import threading, time
from pymavlink import mavutil

PORT = '/dev/ttyAMA0'
BAUD = 921600
RATE_HZ = 30
MAV_FRAME_LOCAL_NED = 1
TYPE_MASK = 0xFF8
OFFBOARD = 6 << 16

conn = mavutil.mavlink_connection(PORT, baud=BAUD)
conn.mav.heartbeat_send(18, 8, 0, 0, 4, 3)

def wait_msg(type_, timeout=10):
    t0 = time.time()
    while time.time() - t0 < timeout:
        m = conn.recv_match(blocking=True, timeout=1)
        if m is not None and m.get_type() == type_:
            return m
    return None

# position actuelle = cible de hover (lue UNE FOIS au démarrage)
pos = wait_msg('LOCAL_POSITION_NED')
if pos is None:
    raise SystemExit('ERREUR: pas de LOCAL_POSITION_NED — lien vivant ?')
cible = [pos.x, pos.y, pos.z]
print(f'Cible de hover (NED): x={pos.x:.2f} y={pos.y:.2f} z={pos.z:.2f}')

# stream de setpoints 30 Hz — DOIT tourner AVANT que le pilote bascule en OFFBOARD
stop = threading.Event()
def stream():
    periode = 1.0 / RATE_HZ
    t_next = time.time()
    while not stop.is_set():
        t_ms = int(time.time() * 1000) & 0xFFFFFFFF
        conn.mav.set_position_target_local_ned_send(
            t_ms, conn.target_system, conn.target_component,
            MAV_FRAME_LOCAL_NED, TYPE_MASK,
            cible[0], cible[1], cible[2], 0, 0, 0, 0, 0, 0, 0, 0)
        t_next += periode
        time.sleep(max(0.0, t_next - time.time()))

threading.Thread(target=stream, daemon=True).start()
print(f'Stream {RATE_HZ} Hz actif. Bascule le switch RC en OFFBOARD quand tu veux.')

# attente du passage en OFFBOARD (fait par le pilote via le switch RC)
print('En attente du passage en OFFBOARD (switch RC)...')
t0 = time.time()
while time.time() - t0 < 120:   # timeout 2 min
    m = conn.recv_match(blocking=True, timeout=1)
    if m is not None and m.get_type() == 'HEARTBEAT' and m.custom_mode == OFFBOARD:
        print('✓ OFFBOARD actif — hover infini (rebascule le switch en manuel pour sortir)')
        break
else:
    stop.set(); raise SystemExit('OFFBOARD jamais passé (timeout 2 min)')

# hover infini : on surveille juste que le mode reste OFFBOARD
try:
    while True:
        m = conn.recv_match(blocking=True, timeout=1)
        if m is not None and m.get_type() == 'HEARTBEAT' and m.custom_mode != OFFBOARD:
            print('→ retour en mode manuel détecté → fin du script (le pilote a repris la main)')
            break
        time.sleep(0.2)
except KeyboardInterrupt:
    print('→ Ctrl+C → fin du script')
finally:
    stop.set()
    print('Stream arrêté. Fin.')