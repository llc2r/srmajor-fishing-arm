"""Lightweight HTTP JPEG + MJPEG server for Sipeed MaixCAM2 (port 8080)."""
import threading, time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from maix import camera

W, H = 640, 480
LOCK = threading.Lock()
LATEST = {'jpg': b'', 'ts': 0.0, 'seq': 0}

def capture_loop():
    cam = camera.Camera(W, H)
    while True:
        img = cam.read()
        jpg = img.to_jpeg(quality=80).to_bytes()
        with LOCK:
            LATEST['jpg'] = jpg
            LATEST['ts'] = time.time()
            LATEST['seq'] += 1
        time.sleep(0.035)

class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass
    def do_GET(self):
        if self.path.startswith('/health'):
            with LOCK:
                body = f'{{"ok":true,"seq":{LATEST["seq"]},"ts":{LATEST["ts"]:.3f},"w":{W},"h":{H}}}'.encode()
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path.startswith('/frame.jpg'):
            with LOCK:
                jpg = LATEST['jpg']
            self.send_response(200 if jpg else 503)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Content-Length', str(len(jpg)))
            self.end_headers()
            if jpg:
                self.wfile.write(jpg)
        elif self.path.startswith('/mjpeg'):
            self.send_response(200)
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
            self.end_headers()
            try:
                while True:
                    with LOCK:
                        jpg = LATEST['jpg']
                    if jpg:
                        self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(jpg)).encode() + b'\r\n\r\n' + jpg + b'\r\n')
                    time.sleep(0.05)
            except Exception:
                pass
        else:
            self.send_response(404)
            self.end_headers()

class CamHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

if __name__ == '__main__':
    threading.Thread(target=capture_loop, daemon=True).start()
    CamHTTPServer(('0.0.0.0', 8080), Handler).serve_forever()
