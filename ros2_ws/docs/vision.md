# Vision : caméra IMX296, ArUco 3 cm à 3 m, vidéo FPV

## Fichiers

| Fichier | Rôle |
|---|---|
| `src/beeware_vision/beeware_vision/aruco_detector.py` | Capture + détection ArUco + distance + UDP + MJPEG. **Python système** (`/usr/bin/python3`, picamera2) |
| `src/beeware_vision/beeware_vision/vision_bridge_node.py` | Pont ROS : UDP → `/beeware/vision/aruco_target` (ArucoTarget) et `/beeware/camera/image_compressed` (CompressedImage) |
| `src/beeware_vision/beeware_vision/calibrate_camera.py` | Calcule `focal_px` (marqueur de taille connue à distance connue) |
| `src/beeware_vision/beeware_vision/generate_aruco.py` | Génère le PNG du marqueur à imprimer (3 cm, 300 dpi) |
| `src/beeware_vision/config/camera.json` | Réglages caméra (résolution, focale, taille marqueur, ports UDP/MJPEG) |

## Distance du marqueur

```
distance_m = focal_px * taille_reelle_m / taille_marqueur_px
```

- `focal_px` : focale en pixels à la résolution de capture (1456x1088). Valeur de départ 1740 (objectif 6 mm, pixel 3,45 µm) — **à calibrer** :
  ```bash
  /usr/bin/python3 src/beeware_vision/beeware_vision/calibrate_camera.py --distance-m 3.0 --size-m 0.03
  ```
- 3 cm à 3 m ≈ 17 px en pleine résolution : c'est pourquoi la détection se fait en 1456x1088 (le stream MJPEG est réduit à 640x480).

## Marqueur

```bash
/usr/bin/python3 src/beeware_vision/beeware_vision/generate_aruco.py --id 0 --size-cm 3 --dpi 300 --out aruco_id0.png
# imprimer à l'échelle 100 %, mesurer au mètre (3,0 cm hors marge blanche)
```

## Topics

```bash
ros2 topic echo /beeware/vision/aruco_target    # visible, id, err_x_norm, err_y_norm, side_px, distance_m...
ros2 topic echo /beeware/camera/image_compressed --field format
ros2 run image_tools showimage /beeware/camera/image_compressed
```

## Stream MJPEG (navigateur, via SSH)

```bash
ssh -L 5000:localhost:5000 martin@barrypi.local
# navigateur : http://localhost:5000   (snapshot : http://localhost:5000/snapshot.jpg)
```

Voir `docs/ssh_video.md` pour tous les tunnels.
