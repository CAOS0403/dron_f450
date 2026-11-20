"""Camara OV9281 + servidor de video MJPEG, compartido por los demas scripts."""
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
from picamera2 import Picamera2


class Camera:
    """Entrega cuadros en gris (la OV9281 es monocromatica)."""

    def __init__(self, index=0, width=1280, height=800, fps=60):
        self.w, self.h = width, height
        self.cam = Picamera2(index)
        self.cam.configure(self.cam.create_video_configuration(
            main={"size": (width, height), "format": "YUV420"},
            controls={"FrameRate": fps}))
        self.cam.start()

    def gray(self):
        # En YUV420 el plano Y (las primeras `h` filas) ya es la imagen en gris.
        return self.cam.capture_array("main")[: self.h, : self.w]


class VideoServer:
    """Sirve el ultimo cuadro publicado en http://<ip>:<port>/ como MJPEG."""

    def __init__(self, port=8000, max_fps=30):
        self._frame = None
        self._lock = threading.Lock()
        server = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                if self.path != "/":
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while True:
                        with server._lock:
                            frame = server._frame
                        if frame is not None:
                            # Se codifica aqui y no en el ciclo de deteccion para no frenarlo.
                            ok, jpg = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
                            if ok:
                                self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n"
                                                 + jpg.tobytes() + b"\r\n")
                        time.sleep(1 / max_fps)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def log_message(self, *_):
                pass

        httpd = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        threading.Thread(target=httpd.serve_forever, daemon=True).start()
        print(f"Video en http://192.168.137.242:{port} (cable) o http://10.42.0.1:{port} (Wi-Fi dron-pi)  (Ctrl+C para salir)", flush=True)

    def publish(self, frame_bgr):
        with self._lock:
            self._frame = frame_bgr


def put_lines(img, lines, color=(0, 255, 0)):
    for i, text in enumerate(lines):
        cv2.putText(img, text, (10, 30 + 32 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 4)
        cv2.putText(img, text, (10, 30 + 32 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
