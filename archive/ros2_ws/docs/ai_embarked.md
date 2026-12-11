# 🤖 IA embarquée low-cost sur Raspberry Pi 5 — guide 2026

Objectif BeeWare : détecter un **frelon asiatique** en vol, embarqué, sans cloud, pour un coût minimal.

Résumé des recherches 2026 (benchmarks communautaires, docs officielles) :

| Option | Coût | Perf détection (YOLO nano) | Verdict |
|---|---|---|---|
| **CPU RPi 5 seul, modèle nano INT8 (TFLite/NCNN), entrée 320×320** | **0 €** | **~30-40 FPS** | ✅ **Commencer par là** — largement suffisant pour un gros objet (frelon ~3 cm) |
| CPU RPi 5 seul, entrée 640×640 | 0 € | ~5-10 FPS | acceptable en vol lent |
| **AI HAT+ Hailo-8L (13 TOPS)** | ~70 € | YOLOv8n ~100+ FPS, modèles moyens possibles | ✅ meilleur rapport perf/prix si le CPU ne suffit pas |
| AI HAT+ Hailo-8 (26 TOPS) | ~130 € | YOLOv8l ~50 FPS (Sixfab) | overkill pour BeeWare |
| Google Coral USB TPU (4 TOPS) | ~60 € | YOLOv4-tiny ~30 FPS (TFLite) | alternative, bien supporté TFLite, mais生态 aging |
| DEEPX (DX-L1 etc.) | ~100-200 € | bon, mais support ROS/Frigate encore jeune (2026) | à surveiller |

> L'ancien **AI Kit M.2 Hailo-8L** n'est plus produit en 2026 ; remplacé par le **AI HAT+** (même puce Hailo-8L 13 TOPS, format HAT+ officiel, supporté par Raspberry Pi).

---

## Recommandation BeeWare (par coût croissant)

### 🥇 Niveau 1 — 0 €, CPU seul (à tester d'abord)
Modèle **YOLO11n ou YOLOv8n**, quantifié **INT8**, runtime **TFLite (LiteRT)** ou **NCNN**, entrée **320×320** :
- ~30-40 FPS sur le CPU du Pi 5 (benchmarks 2025-2026, quantized YOLOv8/v11 on RPi5).
- Un frelon à 1-3 m occupe ~30-100 px dans l'image → 320×320 suffit amplement.
- Coût : 0 €. Latence ~25-30 ms → OK pour du suivi.

Pipeline :
```
caméra IMX296 (1456×1088, gris) -> resize 320×320 -> YOLO11n INT8 -> bbox frelon
   -> coordonnées normalisées -> même topic /beeware/vision/target (générique)
   -> flight_controller_node (même logique de suivi que ArUco)
```

À installer sur la Pi :
```bash
pip install ultralytics ai-edge-litert   # ou : pip install ncnn
# export du modèle :
#   from ultralytics import YOLO
#   YOLO('yolo11n.pt').export(format='ncnn')        # ou 'tflite' (INT8 via quantization)
```

### 🥈 Niveau 2 — ~70 €, AI HAT+ Hailo-8L (si besoin de plus)
Si le CPU rame (résolution plus haute, modèle plus gros, ou multi-caméras) :
- **Raspberry Pi AI HAT+ 13 TOPS (Hailo-8L)**, ~70 €, se clipse sur le connecteur PCIe/HAT+ du Pi 5.
- YOLOv8n : ~100+ FPS ; permet du 640×640 à ~30-60 FPS, ou YOLOv8s comfortably.
- Runtime : **HailoRT** + modèles `.hef` (compilés via Hailo Dataflow Compiler, ou précompilés depuis le Hailo Model Zoo).
- Intégration ROS 2 : le détecteur tourne dans le même process que `aruco_detector.py` (Python système), envoie le résultat en UDP JSON sur le même port 9876 → **aucun changement côté ROS 2** (le `vision_bridge_node` et le `flight_controller_node` restent identiques, juste le topic transporte une cible générique).

### 🥉 Niveau 3 — ~60 €, Coral USB TPU
- YOLOv4-tiny / MobileNet-SSD en TFLite-EDGE-TPU, ~30 FPS.
- Bien si on a déjà un Coral, mais écosystème vieillissant (Google a ralenti les mises à jour).

---

## Architecture proposée (indépendante du backend IA)

Garder la séparation actuelle **vision (Python système) → UDP → ROS 2** :

```
aruco_detector.py  ──┐
                     ├─► UDP 9876 (JSON) ─► vision_bridge_node ─► /beeware/vision/target
hornets_detector.py ─┘         (même format, champ "class": "hornet" ou "aruco")
```

Le `flight_controller_node` ne change pas : il suit ce qui est publié sur `/beeware/vision/target`. Pour l'instant c'est `ArucoTarget` ; plus tard un message générique `Target { class, err_x_norm, err_y_norm, distance_m, confidence }`.

## Dataset frelon asiatique
- Classes : `vespa_velutina` (frelon asiatique) vs `vespa_crabro` (frelon européen) vs `abeille`/`faux positif`.
- Sources : images libres (iNaturalist, GBIF), vidéos de nids, + **tes propres captures** en vol (les meilleures).
- Augmentation : flou de mouvement (global shutter aide), basse lumière, contre-jour.
- Taille : quelques centaines d'images annotées suffisent pour un nano.

## Coût total conseillé pour BeeWare

| Scénario | Matériel IA | Coût | FPS | Suffisant ? |
|---|---|---|---|---|
| POC / tests cet après-midi | aucun (ArUco seul) | 0 € | — | ✅ pour valider la chaîne vision→contrôle |
| Détection frelon, vol lent | CPU + YOLO11n INT8 320px | 0 € | ~30 | ✅ très probablement oui |
| Détection + tracking robuste, 640px | AI HAT+ Hailo-8L | ~70 € | ~60-100 | ✅ confort |

**Conseil** : valide d'abord toute la chaîne avec l'ArUco (gratuit), puis branche YOLO11n INT8 sur le CPU (gratuit), et n'achète le Hailo-8L AI HAT+ que si les benchmarks sur TA caméra/résolution montrent que le CPU ne tient pas la cadence.
