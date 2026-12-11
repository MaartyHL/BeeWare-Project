# Liaison UART Pixhawk <-> Raspberry Pi 5 (toutes les données, bien rangées)

## Câblage (déjà en place)

| Pixhawk TELEM 2 | Rôle | Raspberry Pi 5 (header 40 broches) |
|---|---|---|
| Broche 2 (TX) | émission série | broche 10 (GPIO 15, RX) |
| Broche 3 (RX) | réception série | broche 8 (GPIO 14, TX) |
| Broche 6 (GND) | masse commune | broche 6 (GND) |

Baud : 921600 (`SER_TEL2_BAUD` dans PX4). Périphérique Linux : `/dev/ttyAMA0`.

## Chaîne logicielle (installée par `scripts/setup_link.sh`)

```
Pixhawk TELEM2 (/dev/ttyAMA0 @921600)
   |
   v
mavlink-router  (seul maître du port série, service systemd)
   |-- UDP 127.0.0.1:14660 --> MicroXRCEAgent udp4 -p 14660  --> topics micro-ROS /fmu/in, /fmu/out
   |-- UDP 127.0.0.1:14661 --> beeware_link/mavlink_bridge_node --> /beeware/mavlink/*, /beeware/rc/channels
   \-- TCP :5760           --> QGroundControl (via `ssh -L 5760:localhost:5760`)
```

- **mavlink-router** : config dans `scripts/mavlink-router.conf` (copiée dans `/etc/mavlink-router/main.conf`).
- **MicroXRCEAgent** : reste le pont micro-ROS pour le contrôle (`/fmu/*`), mais bascule en mode `udp4 -p 14660` (drop-in systemd installé par le script).
- **beeware_link/mavlink_bridge_node** : lit **tout** le flux MAVLink et publie chaque type de message sur son propre topic.

## Topics publiés par le pont

| Topic | Type | Contenu |
|---|---|---|
| `/beeware/mavlink/<message>` | `std_msgs/String` (JSON) | **chaque type de message MAVLink** reçu (attitude, gps_raw_int, sys_status, battery_status, vfr_hud, distance_sensor, esc_status...) |
| `/beeware/mavlink/raw_in` | `std_msgs/UInt8MultiArray` | trames brutes (si `publish_raw: true`) |
| `/beeware/rc/channels` | `beeware_msgs/RcChannels` | canaux RC bruts (PWM 1000..2000) |
| `/beeware/link/status` | `std_msgs/String` (JSON, 1 Hz) | octets/s, messages/s, liste des topics actifs |

Streams demandés à la Pixhawk au démarrage : paramètre `request_streams` dans
`src/beaware_link/config/link.yaml` (format `NOM:hz,NOM:hz,...`). Modifier à
chaud : `ros2 run beeware_link mavlink_cli -- stream ATTITUDE 50`.

## Commandes vers la Pixhawk (via le pont)

```bash
ros2 run beeware_link mavlink_cli -- arm
ros2 run beeware_link mavlink_cli -- disarm
ros2 run beeware_link mavlink_cli -- mode offboard    # manual|stabilized|posctl|altctl|hold|rtl|land|mission|takeoff
ros2 run beeware_link mavlink_cli -- stream ATTITUDE 50
```

## Sans mavlink-router (repli)

Si mavlink-router n'est pas installable : laisser `MicroXRCEAgent serial -D /dev/ttyAMA0 -b 921600`
et lancer le workspace avec `start_link:=false`. Le pilotage reçoit alors la RC
via `/fmu/out/manual_control_input` (px4_msgs) au lieu de `/beeware/rc/channels`.
Le pont peut aussi tourner en direct sur l'UART (`url: "serial:/dev/ttyAMA0:921600"`
dans `link.yaml`) si l'agent micro-ROS est arrêté.
