#!/usr/bin/env python3
"""
BeeWare Project - Générateur de marqueur ArUco prêt à imprimer.

Par défaut : marqueur DICT_4X4_50 ID 0 de 3 cm de côté (hors marge blanche),
à 300 dpi, soit ~354 px -> à imprimer à l'échelle 100 %.

Usage (Python système, ou n'importe quel Python avec opencv) :
  python3 generate_aruco.py --id 0 --size-cm 3 --dpi 300 --out aruco_id0.png
"""

import argparse

import cv2


def generate_aruco(marker_id=0, size_cm=3.0, dpi=300, output_path="aruco_id0.png"):
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    # taille du motif (bordure noire comprise) en pixels à la résolution d'impression
    side_px = int(round(size_cm / 2.54 * dpi))
    if hasattr(cv2.aruco, 'generateImageMarker'):
        marker_img = cv2.aruco.generateImageMarker(dictionary, marker_id, side_px)
    else:
        marker_img = cv2.aruco.drawMarker(dictionary, marker_id, side_px)
    # marge blanche (quiet zone) d'une cellule autour du marqueur
    border = side_px // 6
    bordered = cv2.copyMakeBorder(marker_img, border, border, border, border,
                                  cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(output_path, bordered)
    print(f"[OK] Marqueur ArUco ID {marker_id}, {size_cm} cm de cote, {dpi} dpi "
          f"(motif {side_px} px) -> {output_path}")
    print("     Imprimez à l'échelle 100 % et vérifiez la taille au mètre.")


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--id', type=int, default=0)
    parser.add_argument('--size-cm', type=float, default=3.0)
    parser.add_argument('--dpi', type=int, default=300)
    parser.add_argument('--out', default='aruco_id0.png')
    args = parser.parse_args()
    generate_aruco(args.id, args.size_cm, args.dpi, args.out)
