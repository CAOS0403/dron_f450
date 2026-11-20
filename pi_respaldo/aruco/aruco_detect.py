#!/usr/bin/env python3
"""Detecta marcadores ArUco con la OV9281 y los muestra en el navegador.

Uso:
    python3 aruco_detect.py                  # camara 0, DICT_4X4_50
    python3 aruco_detect.py --camera 1 --dict DICT_6X6_250

Abre http://192.168.137.242:8000 en el navegador de Windows para ver el video.
"""
import argparse
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
from picamera2 import Picamera2

parser = argparse.ArgumentParser()
parser.add_argument("--camera", type=int, default=0)
parser.add_argument("--dict", default="DICT_4X4_50")
parser.add_argument("--width", type=int, default=1280)
parser.add_argument("--height", type=int, default=800)
parser.add_argument("--port", type=int, default=8000)
args = parser.parse_args()

detector = cv2.aruco.ArucoDetector(
    cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, args.dict)),
    cv2.aruco.DetectorParameters(),
)

latest_jpeg = None
lock = threading.Lock()


def capture_loop():
    global latest_jpeg
    cam = Picamera2(args.camera)
    # La OV9281 es monocromatica: pedimos YUV420 y usamos solo el plano Y (gris).
    cam.configure(cam.create_video_configuration(
        main={"size": (args.width, args.height), "format": "YUV420"}))
    cam.start()
    last_ids = None
    frames, t0 = 0, time.time()
    while True:
        gray = cam.capture_array("main")[: args.height, : args.width]
        corners, ids, _ = detector.detectMarkers(gray)

        view = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(view, corners, ids)
        found = sorted(ids.flatten().tolist()) if ids is not None else []
        if found != last_ids:
            print("Marcadores:", found if found else "ninguno", flush=True)
            last_ids = found

        frames += 1
        fps = frames / (time.time() - t0)
        cv2.putText(view, f"{fps:.0f} fps", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        ok, jpg = cv2.imencode(".jpg", view, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with lock:
                latest_jpeg = jpg.tobytes()


class Stream(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path != "/":
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.end_headers()
        try:
            while True:
                with lock:
                    jpg = latest_jpeg
                if jpg:
                    self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n\r\n" + jpg + b"\r\n")
                time.sleep(1 / 30)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, *_):
        pass


threading.Thread(target=capture_loop, daemon=True).start()
print(f"Video en http://192.168.137.242:{args.port}  (Ctrl+C para salir)")
ThreadingHTTPServer(("0.0.0.0", args.port), Stream).serve_forever()
