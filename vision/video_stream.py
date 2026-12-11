# vision/video_stream.py — flux vidéo MJPEG depuis la Pi (NE TOURNE QUE SUR LA PI)
# Ouvrir http://<ip-pi>:8000/ dans un navigateur -> flux live en grand
import platform
if platform.machine() != "aarch64":
    raise SystemExit("Ce script ne tourne que sur la Pi (caméra IMX296). PC -> juste éditer le code.")
import cv2, threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from picamera2 import Picamera2

picam2 = Picamera2()
cfg = picam2.create_video_configuration(main={"size": (1280, 720), "format": "YUV420"})
picam2.configure(cfg); picam2.start()
W, H = 1280, 720

lock = threading.Lock()
frame_jpeg = None

def producer():
    global frame_jpeg
    while True:
        buf = picam2.capture_array()
        gray = buf[:H]                              # plan Y = image N&B
        ok, jpg = cv2.imencode('.jpg', gray)
        with lock:
            frame_jpeg = jpg.tobytes()

threading.Thread(target=producer, daemon=True).start()

PAGE = b"""<!DOCTYPE html><html><head><meta charset="utf-8"><title>BeeWare cam</title>
<style>body{margin:0;background:#111}img{width:100vw;height:100vh;object-fit:contain}</style>
</head><body>
<img id="f" src="/frame.jpg">
<script>
setInterval(() => { document.getElementById('f').src = '/frame.jpg?t=' + Date.now(); }, 100);
</script>
</body></html>"""

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path.startswith('/frame.jpg'):
            with lock:
                data = frame_jpeg
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.end_headers()
            self.wfile.write(data)
        else:
            self.send_response(200)
            self.send_header('Content-Type', 'text/html')
            self.end_headers()
            self.wfile.write(PAGE)

    def log_message(self, *a):
        pass

server = HTTPServer(('0.0.0.0', 8000), Handler)
print('Stream live sur http://172.20.10.6:8000/')
server.serve_forever()