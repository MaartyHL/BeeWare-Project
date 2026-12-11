# vision/aruco_stream.py — tout-en-un vision (NE TOURNE QUE SUR LA PI)
#  - détection ArUco en pleine résolution (terminal : id + distance en m)
#  - stream annoté (contour du marqueur) sur http://<ip-pi>:8000/
import platform
if platform.machine() != "aarch64":
    raise SystemExit("Ce script ne tourne que sur la Pi (caméra IMX296).")
import threading
import cv2
import numpy as np
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from picamera2 import Picamera2

# --- calibration (mesures réelles Pi, objectif 3 mm, marqueur 3 cm) ---
W, H = 1440, 1080            # résolution de détection (pleine res caméra)
F_PX = 700                   # focale effective en pixels
MARKER_M = 0.03              # taille réelle du marqueur (m)
ARUCO_DICT = cv2.aruco.DICT_4X4_250
STREAM_W, STREAM_H = 640, 480   # résolution du stream vidéo
JPEG_Q = 60
FPS = 30

picam2 = Picamera2()
cfg = picam2.create_video_configuration(main={"size": (W, H), "format": "YUV420"})
picam2.configure(cfg)
picam2.set_controls({"FrameRate": FPS})
picam2.start()

detector = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(ARUCO_DICT))

lock = threading.Lock()
frame_jpeg = None

def producer():
    global frame_jpeg
    n = 0
    while True:
        buf = picam2.capture_array()
        gray = buf[:H]                                   # plan Y = image N&B

        corners, ids, _ = detector.detectMarkers(gray)
        vis = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)          # copie couleur pour l'affichage
        if ids is not None:
            largeur_px = np.linalg.norm(corners[0][0][0] - corners[0][0][1])
            distance_m = F_PX * MARKER_M / largeur_px
            cv2.aruco.drawDetectedMarkers(vis, corners, ids, borderColor=(0, 255, 0))  # contour VERT
            if n % 10 == 0:
                print(f"ArUco id={ids[0][0]}  largeur={largeur_px:.1f}px  distance={distance_m:.2f} m", flush=True)

        small = cv2.resize(vis, (STREAM_W, STREAM_H))           # stream allégé
        ok, jpg = cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, JPEG_Q])
        with lock:
            frame_jpeg = jpg.tobytes()
        n += 1

threading.Thread(target=producer, daemon=True).start()

PAGE = b"""<!DOCTYPE html><html><head><meta charset="utf-8"><title>BeeWare ArUco</title>
<style>body{margin:0;background:#111}img{width:100vw;height:100vh;object-fit:contain}</style>
</head><body>
<img id="f" src="/frame.jpg">
<script>
setInterval(() => { document.getElementById('f').src = '/frame.jpg?t=' + Date.now(); }, 80);
</script>
</body></html>"""

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.startswith('/frame.jpg'):
            with lock:
                data = frame_jpeg
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)
        else:
            self.send_response(200)
            self.send_header('Content-Type', 'text/html')
            self.end_headers()
            self.wfile.write(PAGE)

    def log_message(self, *a):
        pass

server = ThreadingHTTPServer(('0.0.0.0', 8000), Handler)
print('Stream annoté sur http://172.20.10.6:8000/  —  distance affichée dans ce terminal', flush=True)
server.serve_forever()
