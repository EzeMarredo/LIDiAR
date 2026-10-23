"""
ESP32-CAM falsa: sirve imágenes como stream MJPEG con las mismas rutas.

Para probar el pipeline sin la placa (o con fotos sacadas en la pista):
    ros2 run caid_camera fake_esp32cam --images fotos/            # carpeta o un .jpg
    ros2 run caid_camera camera_node --ros-args \
        -p url:=http://127.0.0.1:8081/stream -p control_url:=http://127.0.0.1:8080

Puertos por defecto 8080 (control) y 8081 (stream) para no necesitar root.
Rutas iguales al firmware: /stream, /capture, /control, /status.
"""

import argparse
import glob
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
import threading
import time
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

BOUNDARY = '123456789000000000000987654321'


def load_frames(path):
    if os.path.isdir(path):
        files = sorted(glob.glob(os.path.join(path, '*.jp*g')) +
                       glob.glob(os.path.join(path, '*.png')))
    else:
        files = [path]
    frames = []
    for f in files:
        img = cv2.imread(f)
        if img is not None:
            frames.append(cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes())
    return frames


def test_pattern():
    img = np.full((480, 640, 3), 180, np.uint8)
    cv2.putText(img, 'fake_esp32cam', (170, 240), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 0, 0), 2)
    return [cv2.imencode('.jpg', img)[1].tobytes()]


def make_handler(state):
    class Handler(BaseHTTPRequestHandler):

        def log_message(self, *args):
            pass

        def do_GET(self):
            u = urlparse(self.path)
            if u.path == '/stream':
                self.send_response(200)
                self.send_header('Content-Type', f'multipart/x-mixed-replace;boundary={BOUNDARY}')
                self.end_headers()
                i = 0
                try:
                    while not state['stop']:
                        jpg = state['frames'][i % len(state['frames'])]
                        i += 1
                        self.wfile.write(f'\r\n--{BOUNDARY}\r\nContent-Type: image/jpeg\r\n'
                                         f'Content-Length: {len(jpg)}\r\n\r\n'.encode())
                        self.wfile.write(jpg)
                        time.sleep(1.0 / state['fps'])
                except (BrokenPipeError, ConnectionResetError):
                    return
            elif u.path == '/capture':
                jpg = state['frames'][0]
                self.send_response(200)
                self.send_header('Content-Type', 'image/jpeg')
                self.end_headers()
                self.wfile.write(jpg)
            elif u.path == '/control':
                q = parse_qs(u.query)
                if 'var' not in q or 'val' not in q:
                    self.send_error(400)
                    return
                state['settings'][q['var'][0]] = int(q['val'][0])
                self.send_response(200)
                self.end_headers()
                self.wfile.write(b'ok')
            elif u.path == '/status':
                self.send_response(200)
                self.send_header('Content-Type', 'application/json')
                self.end_headers()
                self.wfile.write(json.dumps(state['settings']).encode())
            else:
                self.send_error(404)
    return Handler


def serve(frames, control_port=8080, stream_port=8081, fps=15.0, host='127.0.0.1'):
    """Levanta los dos servidores en hilos y devuelve (state, servers)."""
    state = {'frames': frames, 'fps': fps, 'settings': {}, 'stop': False}
    servers = []
    for port in (control_port, stream_port):
        srv = ThreadingHTTPServer((host, port), make_handler(state))
        srv.daemon_threads = True
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        servers.append(srv)
    return state, servers


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--images', default='', help='carpeta o archivo de imagen')
    ap.add_argument('--fps', type=float, default=15.0)
    ap.add_argument('--control-port', type=int, default=8080)
    ap.add_argument('--stream-port', type=int, default=8081)
    args, _ = ap.parse_known_args()
    frames = load_frames(args.images) if args.images else test_pattern()
    if not frames:
        raise SystemExit(f'no hay imágenes en {args.images}')
    serve(frames, args.control_port, args.stream_port, args.fps)
    print(f'stream:  http://127.0.0.1:{args.stream_port}/stream  ({len(frames)} imágenes)')
    print(f'control: http://127.0.0.1:{args.control_port}/control?var=awb&val=0')
    try:
        while True:
            time.sleep(1)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
