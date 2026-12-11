import cv2, threading
from http.server import BaseHTTPRequestHandler, HTTPServer
from picamera2 import Picamera2

picam2 = Picamera2()
cfg = picam2.create_video_configuration(main={"size": (640, 480), "format": "YUV420"})
picam2.configure(cfg)
picam2.start()

lock = threading.Lock()
frame_jpeg = None

def producer():
    global frame_jpeg
    while True :
        buf = picam2.capture_array()
        gray = buf[:480]
        ok, jpg = cv2.imencode('.jpg', gray)
        with lock:
            frame_jpeg = jpg.tobytes()

threading.Thread(target=producer, daemon=True).start()

class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200)
        self.send_header('Content-Type', 'image/jpeg')
        self.end_headers()
        with lock:
            self.wfile.write(frame_jpeg)

    def log_message(self, *a): # silence les logs dans le terminal
        pass

server = HTTPServer(('0.0.0.0', 8000), Handler)
print('Stream sur http://172.20.10.6:8000/')
server.serve_forever()