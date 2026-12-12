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

# Position initiale lue UNE FOIS au démarrage : sert UNIQUEMENT à alimenter le stream
# de setpoints dès le départ (PX4 exige des setpoints AVANT le passage en OFFBOARD).
# La vraie cible de hover sera re-figée à chaque passage en OFFBOARD (voir boucle principale).
pos = wait_msg('LOCAL_POSITION_NED')
if pos is None:
    raise SystemExit('ERREUR: pas de LOCAL_POSITION_NED — lien vivant ?')
cible = [pos.x, pos.y, pos.z]

# stream de setpoints 30 Hz — DOIT tourner AVANT que le pilote bascule en OFFBOARD
stop = threading.Event()
def stream():
    periode = 1.0 / RATE_HZ
    t_next = time.time()
    while not stop.is_set():
        if cible is not None:   # dès qu'une cible existe, on l'envoie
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
# tant qu'on est en manuel, on rafraîchit la cible ; au moment du OFFBOARD, on la fige
print('En attente du passage en OFFBOARD (switch RC)...')
t0 = time.time()
offboard = False
while time.time() - t0 < 120 and not offboard:   # timeout 2 min
    m = conn.recv_match(blocking=True, timeout=1)
    if m is not None and m.get_type() == 'HEARTBEAT' and m.custom_mode == OFFBOARD:
        pos = wait_msg('LOCAL_POSITION_NED', timeout=2)   # position lue UNE SEULE FOIS ici
        if pos is not None:
            cible = [pos.x, pos.y, pos.z]                # FIGE la cible
            offboard = True
if not offboard:
    stop.set(); raise SystemExit('OFFBOARD jamais passé ou pas de position (timeout 2 min)')

# BOUCLE PRINCIPALE : on enchaîne les phases OFFBOARD.
#  - en manuel : on rafraîchit la cible en continu
#  - à chaque passage en OFFBOARD : on fige la cible et on hover
#  - au retour en manuel : on repart attendre le prochain OFFBOARD (nouvelle cible)
print('Boucle active : chaque passage en OFFBOARD fige une nouvelle cible. Ctrl+C pour quitter.')
try:
    in_offboard = True   # on vient d'entrer
    while True:
        m = conn.recv_match(blocking=True, timeout=1)
        if m is None:
            continue
        if m.get_type() == 'HEARTBEAT':
            if m.custom_mode == OFFBOARD and not in_offboard:
                # Passage en OFFBOARD : on lit la position UNE SEULE FOIS, maintenant
                pos = wait_msg('LOCAL_POSITION_NED', timeout=2)
                if pos is None:
                    continue
                cible = [pos.x, pos.y, pos.z]      # FIGE la cible pour toute la phase OFFBOARD
                in_offboard = True
                print(f'✓ OFFBOARD — hover figé sur x={cible[0]:.2f} y={cible[1]:.2f} z={cible[2]:.2f}')
            elif m.custom_mode != OFFBOARD and in_offboard:
                in_offboard = False               # retour manuel : on attend le prochain OFFBOARD
                print('→ mode manuel : en attente du prochain OFFBOARD (nouvelle cible au prochain passage)')
        time.sleep(0.1)
except KeyboardInterrupt:
    print('→ Ctrl+C → fin du script')
finally:
    stop.set()
    print('Stream arrêté. Fin.')