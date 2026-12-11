# Canaux RC bruts reçus de la Pixhawk (message MAVLink RC_CHANNELS), publiés par
# beeware_link/mavlink_bridge_node. Valeurs en PWM (typiquement 1000..2000 µs).

std_msgs/Header header

uint16[18] channels      # canaux 1..18 (index 0 = canal 1) ; 0 = canal absent
uint8 channel_count     # nombre de canaux reçus
uint8 rssi              # qualité du lien RC (0..254, 255 = invalide)
