#!/usr/bin/env python3
"""
BeeWare Project - Calibration de la focale de la caméra (pour la distance ArUco).

Principe : distance_m = focal_px * taille_reelle_m / taille_marqueur_px
On mesure `taille_marqueur_px` à une distance connue -> focal_px.

Usage (Python système, caméra branchée) :
  /usr/bin/python3 calibrate_camera.py --distance-m 3.0 --size-m 0.03 --samples 30

Le résultat (focal_px) est écrit dans config/camera.json.
"""

import argparse
import json
import os
import time

import cv2
import numpy as np

try:
    from picamera2 import Picamera2
except ImportError:
    print("Erreur : picamera2 introuvable. Lancez avec le Python systeme (/usr/bin/python3).")
    raise SystemExit(1)

DEFAULT_CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              '..', 'config', 'camera.json')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    parser.add_argument('--distance-m', type=float, default=3.0,
                        help="distance connue caméra <-> marqueur (m)")
    parser.add_argument('--size-m', type=float, default=0.03,
                        help="taille réelle du marqueur (m), ex 0.03 = 3 cm")
    parser.add_argument('--samples', type=int, default=30)
    args = parser.parse_args()

    with open(args.config, 'r', encoding='utf-8') as f:
        cfg = json.load(f)
    W, H = int(cfg['image_width']), int(cfg['image_height'])
    marker_id = int(cfg['marker_id'])
    dict_name = cfg.get('aruco_dict', 'DICT_4X4_50')

    picam2 = Picamera2()
    picam2.configure(picam2.create_video_configuration(
        main={"size": (W, H), "format": "RGB888"}))
    picam2.start()
    time.sleep(1.0)

    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dict_name))
    parameters = cv2.aruco.DetectorParameters()
    detector = (cv2.aruco.ArucoDetector(dictionary, parameters)
                if hasattr(cv2.aruco, 'ArucoDetector') else None)

    sides = []
    print(f"Mesure de la focale : placez le marqueur ID {marker_id} "
          f"({args.size_m * 100:.1f} cm) à {args.distance_m} m, face caméra. "
          f"Collecte de {args.samples} échantillons...")
    try:
        while len(sides) < args.samples:
            frame = picam2.capture_array()
            gray = frame if frame.ndim == 2 else cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            if detector is not None:
                corners, ids, _ = detector.detectMarkers(gray)
            else:
                corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)
            if ids is not None and len(ids) > 0:
                idx = 0
                for i, mid in enumerate(ids.flatten()):
                    if int(mid) == marker_id:
                        idx = i
                        break
                c = corners[idx][0]
                side = float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))
                sides.append(side)
                print(f"  [{len(sides)}/{args.samples}] côté = {side:.2f} px", end='\r')
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        picam2.stop()

    if not sides:
        print("\nAucun marqueur détecté : calibration annulée.")
        return
    side_mean = float(np.mean(sides))
    focal_px = args.distance_m * side_mean / args.size_m
    cfg['focal_px'] = round(focal_px, 1)
    with open(args.config, 'w', encoding='utf-8') as f:
        json.dump(cfg, f, indent=2, ensure_ascii=False)
    print(f"\nFocale calibrée : focal_px = {focal_px:.1f} "
          f"(côté moyen {side_mean:.2f} px à {args.distance_m} m) -> écrit dans {args.config}")
    print(f"Vérification : à 3 m, un marqueur de {args.size_m * 100:.0f} cm fera "
          f"~{focal_px * args.size_m / 3.0:.1f} px.")


if __name__ == '__main__':
    main()
