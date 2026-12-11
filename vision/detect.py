# vision/detect.py — détection ArUco 6x6 + mesure de la taille du marqueur en pixels
# PC (Windows)  : utilise la webcam -> cv2.VideoCapture(0)
# Pi 5 (ARM)   : utilise la Global Shutter Camera IMX296 -> Picamera2 en YUV420 (N&B natif)
import platform
import cv2
import numpy as np

ON_PI = platform.machine() == "aarch64"

F_PX = 700 #focale effective calibrée (ojectif 3mm, mesures réelles Pi)
MARKER_M = 0.03 #taille réelle du marqueur imprimé

if ON_PI:
    from picamera2 import Picamera2
    W, H = 1440, 1080
    picam2 = Picamera2()
    cfg = picam2.create_video_configuration(main={"size": (W, H), "format": "YUV420"})
    picam2.configure(cfg)
    picam2.start()
    def grab():
        buf = picam2.capture_array()
        return buf[:H]                      # plan Y = image N&B, 1 octet/px
else:
    cap = cv2.VideoCapture(0)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    def grab():
        ok, frame = cap.read()
        if not ok:
            raise RuntimeError("webcam illisible")
        return cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_250)
detector = cv2.aruco.ArucoDetector(dictionary)

n = 0
while True:
    img = grab()
    corners, ids, _ = detector.detectMarkers(img)
    n += 1

    if ids is not None:
        largeur_px = np.linalg.norm(corners[0][0][0] - corners[0][0][1])
        cv2.aruco.drawDetectedMarkers(img, corners, ids)
        distance_m = F_PX * MARKER_M / largeur_px
        print("id =", ids[0][0], "largeur_px =", round(largeur_px, 1), "distance_m =", round(distance_m, 2))
        if n % 30 == 0:
            cv2.imwrite("snapshot.jpg", img)

    if not ON_PI:                            # la Pi est headless : pas de fenetre
        cv2.imshow("detect", img)
        if cv2.waitKey(1) == 27:            # Echap pour quitter (PC uniquement)
            break
    if n >= 1000:
        break

if ON_PI:
    picam2.stop()
else:
    cap.release()
cv2.destroyAllWindows()
print("FIN")