# vision/aruco.py — module réutilisable : détection ArUco 4x4 + pose 3D (solvePnP)
# Utilisé par aruco_stream.py (affichage) et flight/vision_position.py (position PX4)
import cv2
import numpy as np

ARUCO_DICT = cv2.aruco.DICT_4X4_250
F_PX = 700.0          # focale effective calibrée (objectif 3 mm, mesures réelles Pi)
MARKER_M = 0.11       # taille réelle du marqueur imprimé (m)


class ArucoPose:
    def __init__(self, width=1440, height=1080, marker_m=MARKER_M, f_px=F_PX):
        self.W, self.H = width, height
        self.marker_m = marker_m
        # matrice intrinsèque (centre = milieu de l'image, distorsion négligée)
        self.K = np.array([[f_px, 0, width / 2],
                           [0, f_px, height / 2],
                           [0, 0, 1]], dtype=np.float64)
        # coins 3D du marqueur dans son repère (plan z=0), même ordre que les coins détectés
        m = marker_m / 2
        self.obj = np.array([[-m, m, 0], [m, m, 0], [m, -m, 0], [-m, -m, 0]], dtype=np.float64)
        self.detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(ARUCO_DICT))

    def detect(self, gray):
        """Retourne (id, tvec, rvec) du premier marqueur, ou None.
        tvec/rvec = pose du marqueur dans le repère caméra (x=droite, y=bas, z=avant)."""
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is None:
            return None
        ok, rvec, tvec = cv2.solvePnP(self.obj, corners[0][0], self.K, np.zeros(5))
        if not ok:
            return None
        return int(ids[0][0]), tvec.flatten(), rvec.flatten()

    def draw(self, vis, gray):
        """Dessine le contour vert des marqueurs détectés sur l'image couleur vis."""
        corners, ids, _ = self.detector.detectMarkers(gray)
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(vis, corners, ids, borderColor=(0, 255, 0))
