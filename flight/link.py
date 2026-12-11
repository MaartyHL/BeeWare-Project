from pymavlink import mavutil

PORT = '/dev/ttyAMA0'
BAUD = 921600

conn = mavutil.mavlink_connection(PORT, baud=BAUD)

conn.mav.heartbeat_send(18, 8, 0, 0, 4, 3)

print("En attente du heartbeat de la Pixhawk...")

while True :
    msg = conn.recv_match(blocking=True, timeout = 2)
    if msg is None:
        print('Timeout, aucun message reçu')
        continue
    if msg.get_type() == 'HEARTBEAT':
        arme = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
        print('HEARTBEAT custom_mode =', msg.custom_mode, 'armé =', arme)