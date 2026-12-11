#!/usr/bin/env python3
"""
BeeWare Project - Détecteur ArUco + stream vidéo FPV (caméra IMX296, picamera2).

ATTENTION : à lancer avec le Python SYSTÈME (3.11), pas dans l'environnement
ROS 2, car picamera2 n'est disponible que hors environnement ROS :
    /usr/bin/python3 aruco_detector.py [--config ../config/camera.json]

Rôle :
  - capture en pleine résolution (1456x1088) pour détecter un petit marqueur
    (3 cm à 3 m ~ 17 px) ;
  - détecte le marqueur ArUco (DICT_4X4_50, ID configurable) et estime la
    DISTANCE :  distance_m = focal_px * taille_reelle_m / taille_px
    (focal_px se calibre avec calibrate_camera.py, voir config/camera.json) ;
  - envoie la cible en UDP JSON sur 127.0.0.1:9876 -> repris en ROS par
    beeware_vision/vision_bridge_node sur /beeware/vision/aruco_target ;
  - envoie l'image JPEG (réduite, ex 640x480) en UDP sur 127.0.0.1:9877 ->
    republiée en ROS sur /beeware/camera/image_compressed ;
  - streame la vidéo en MJPEG sur http://<ip_drone>:5000 (à voir depuis le PC
    via un tunnel SSH : ssh -L 5000:localhost:5000 martin@barrypi.local).
"""

import argparse
import json
import os
import socket
import threading
import time
from http.server import HTTPServer, BaseHTTPRequestHandler

import cv2
import numpy as np

try:
    from picamera2 import Picamera2
except ImportError:
    print("Erreur : picamera2 introuvable. Lancez ce script avec le Python systeme "
          "(/usr/bin/python3), pas dans l'environnement ROS 2.")
    raise SystemExit(1)

DEFAULT_CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              '..', 'config', 'camera.json')


def load_config(path):
    with open(path, 'r', encoding='utf-8') as f:
        return json.load(f)


def get_local_ip():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
    except Exception:
        ip = "127.0.0.1"
    finally:
        s.close()
    return ip


# ---------- Serveur MJPEG (pour le tunnel SSH : http://localhost:5000) ----------

output_frame = None
frame_lock = threading.Lock()


class StreamingHandler(BaseHTTPRequestHandler):
    def log_message(self, *args):  # silence
        pass

    def do_GET(self):
        global output_frame
        if self.path == '/':
            self.send_response(200)
            self.send_header('Content-type', 'text/html; charset=utf-8')
            self.end_headers()
            html = """
            <!DOCTYPE html><html><head><title>BeeWare - FPV ArUco</title><style>
            body{font-family:Arial;background:#121212;color:#fff;text-align:center;margin:0;padding:20px}
            h1{color:#f39c12}.box{display:inline-block;border:3px solid #f39c12;border-radius:8px;overflow:hidden}
            img{display:block;max-width:100%}
            </style></head><body><h1>BeeWare Project - FPV</h1>
            <div class="box"><img src="/stream.mjpg" width="640" height="480"/></div></body></html>
            """
            self.wfile.write(html.encode('utf-8'))
        elif self.path == '/snapshot.jpg':
            with frame_lock:
                data = output_frame
            if data is None:
                self.send_error(503)
                return
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        elif self.path == '/stream.mjpg':
            self.send_response(200)
            self.send_header('Cache-Control', 'no-cache, private')
            self.send_header('Pragma', 'no-cache')
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=FRAME')
            self.end_headers()
            try:
                while True:
                    with frame_lock:
                        data = output_frame
                    if data is None:
                        time.sleep(0.02)
                        continue
                    self.wfile.write(b'--FRAME\r\n')
                    self.send_header('Content-Type', 'image/jpeg')
                    self.send_header('Content-Length', str(len(data)))
                    self.end_headers()
                    self.wfile.write(data)
                    self.wfile.write(b'\r\n')
                    self.wfile.flush()
                    time.sleep(0.03)
            except Exception:
                pass
        else:
            self.send_error(404)


def start_web_server(port):
    HTTPServer(('0.0.0.0', port), StreamingHandler).serve_forever()


# ---------- Programme principal ----------

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--config', default=DEFAULT_CONFIG)
    args = parser.parse_args()
    cfg = load_config(args.config)

    W = int(cfg['image_width'])
    H = int(cfg['image_height'])
    FPS = int(cfg.get('fps', 30))
    FOCAL_PX = float(cfg['focal_px'])
    MARKER_SIZE_M = float(cfg['marker_size_m'])   # 0.03 = marqueur de 3 cm
    MARKER_ID = int(cfg['marker_id'])
    STREAM_W = int(cfg.get('stream_width', 640))
    STREAM_H = int(cfg.get('stream_height', 480))
    JPEG_Q = int(cfg.get('jpeg_quality', 70))
    UDP_T_HOST = cfg.get('udp_target_host', '127.0.0.1')
    UDP_T_PORT = int(cfg['udp_target_port'])
    UDP_I_PORT = int(cfg['udp_image_port'])
    MJPEG_PORT = int(cfg.get('mjpeg_port', 5000))
    MIN_MARKER_PX = float(cfg.get('min_marker_px', 8))
    DICT_NAME = cfg.get('aruco_dict', 'DICT_4X4_50')

    print(f"Camera IMX296 : {W}x{H} @ {FPS} fps (focal_px={FOCAL_PX}, "
          f"marqueur {MARKER_SIZE_M * 100:.0f} cm, ID {MARKER_ID})")
    picam2 = Picamera2()
    config = picam2.create_video_configuration(
        main={"size": (W, H), "format": "RGB888"},
        controls={"FrameRate": FPS})
    picam2.configure(config)
    picam2.start()
    time.sleep(1.0)
    print("Caméra prête.")

    threading.Thread(target=start_web_server, args=(MJPEG_PORT,), daemon=True).start()
    print(f"Stream vidéo : http://{get_local_ip()}:{MJPEG_PORT} "
          f"(depuis le PC : ssh -L {MJPEG_PORT}:localhost:{MJPEG_PORT} martin@barrypi.local)")

    sock_target = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock_image = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, DICT_NAME))
    parameters = cv2.aruco.DetectorParameters()
    parameters.minMarkerPerimeterRate = 0.02  # accepte les petits marqueurs
    detector = (cv2.aruco.ArucoDetector(dictionary, parameters)
                if hasattr(cv2.aruco, 'ArucoDetector') else None)

    cx, cy = W / 2.0, H / 2.0  # centre de l'image de détection
    last_no_marker_sent = 0.0

    print(f"En attente du marqueur ArUco ID {MARKER_ID} "
          f"(attendu ~{FOCAL_PX * MARKER_SIZE_M / 3.0:.0f} px à 3 m)...")

    try:
        while True:
            frame = picam2.capture_array()
            if frame.ndim == 2:
                gray = frame
                display = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
            else:
                gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
                display = frame.copy()

            if detector is not None:
                corners, ids, _ = detector.detectMarkers(gray)
            else:
                corners, ids, _ = cv2.aruco.detectMarkers(gray, dictionary, parameters=parameters)

            payload = {"visible": False, "id": -1, "center_x": 0.0, "center_y": 0.0,
                       "err_x": 0.0, "err_y": 0.0, "err_x_norm": 0.0, "err_y_norm": 0.0,
                       "side_px": 0.0, "distance_m": 0.0}

            if ids is not None and len(ids) > 0:
                # on prend le premier marqueur dont l'ID correspond (ou le premier tout court)
                idx = 0
                for i, mid in enumerate(ids.flatten()):
                    if int(mid) == MARKER_ID:
                        idx = i
                        break
                c = corners[idx][0]
                marker_x = float(np.mean(c[:, 0]))
                marker_y = float(np.mean(c[:, 1]))
                # côté moyen du marqueur (moyenne des 4 côtés)
                side_px = float(np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]))

                if side_px >= MIN_MARKER_PX:
                    err_x = marker_x - cx
                    err_y = marker_y - cy
                    dist_m = FOCAL_PX * MARKER_SIZE_M / side_px
                    payload = {
                        "visible": True, "id": int(ids[idx][0]),
                        "center_x": marker_x, "center_y": marker_y,
                        "err_x": err_x, "err_y": err_y,
                        "err_x_norm": err_x / (W / 2.0), "err_y_norm": err_y / (H / 2.0),
                        "side_px": side_px, "distance_m": dist_m,
                    }
                    # Dessin sur l'image de stream
                    cv2.aruco.drawDetectedMarkers(display, [corners[idx]], [[int(ids[idx][0])]])
                    cv2.line(display, (int(cx), int(cy)), (int(marker_x), int(marker_y)),
                             (0, 255, 0), 2)
                    cv2.circle(display, (int(marker_x), int(marker_y)), 6, (0, 0, 255), -1)
                    cv2.putText(display, f"ID{int(ids[idx][0])} d={dist_m:.2f}m side={side_px:.0f}px",
                                (int(marker_x) + 10, int(marker_y) - 10),
                                cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 2)

            # Envoi UDP de la cible (JSON) vers le pont ROS
            sock_target.sendto(json.dumps(payload).encode('utf-8'), (UDP_T_HOST, UDP_T_PORT))

            # Croix au centre + image streamée (réduite) en JPEG -> UDP + MJPEG
            small = cv2.resize(display, (STREAM_W, STREAM_H))
            cv2.drawMarker(small, (STREAM_W // 2, STREAM_H // 2), (120, 120, 120),
                           cv2.MARKER_CROSS, 20, 1)
            ok, jpeg = cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, JPEG_Q])
            if ok:
                data = jpeg.tobytes()
                if len(data) < 60000:  # doit tenir dans un datagramme UDP
                    sock_image.sendto(data, (UDP_T_HOST, UDP_I_PORT))
                with frame_lock:
                    output_frame = data

            time.sleep(0.005)

    except KeyboardInterrupt:
        print("\nArrêt.")
    finally:
        picam2.stop()


if __name__ == '__main__':
    main()
