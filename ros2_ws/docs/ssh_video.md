# SSH, vidéo en direct et ROS 2 depuis le PC

Connexion à la Pi :
```bash
ssh martin@barrypi.local
```

## Vidéo FPV en direct sur le PC (tunnel SSH vers le MJPEG de la Pi)

```bash
ssh -L 5000:localhost:5000 martin@barrypi.local
# dans un navigateur sur le PC :  http://localhost:5000
# photo instantanée :             http://localhost:5000/snapshot.jpg
```

## QGroundControl sur le PC (tunnel vers mavlink-router)

```bash
ssh -L 5760:localhost:5760 martin@barrypi.local
# dans QGC : connexion TCP à 127.0.0.1:5760
```

## ROS 2 depuis le PC (mêmes topics que sur la Pi)

Installer ROS 2 Humble sur le PC, puis :
```bash
export ROS_DOMAIN_ID=42          # identique à celui de la Pi (voir ~/.bashrc de la Pi)
ssh -L 11311:localhost:11311 -L 11312:localhost:11312 martin@barrypi.local
# ou simplement même réseau : la découverte DDS passe directement
ros2 topic list
ros2 topic echo /beeware/control/debug
ros2 topic echo /beeware/mavlink/attitude
ros2 run image_tools showimage /beeware/camera/image_compressed   # fenêtre graphique (X forwarding ou natif)
ros2 param set /flight_controller_node att_kp 3.5                  # réglage à chaud depuis le PC
ros2 launch beeware_bringup beeaware.launch.py bench_mode:=true    # lancer depuis le PC (les nœuds tournent sur la Pi)
```

Astuce : lancer les nœuds longs dans `tmux` sur la Pi pour survivre à la déconnexion SSH :
```bash
ssh martin@barrypi.local
tmux new -s drone
ros2 launch beeware_bringup beeaware.launch.py bench_mode:=true
# Ctrl-B puis D pour détacher ;  ssh ... -t 'tmux attach -t drone' pour revenir
```
