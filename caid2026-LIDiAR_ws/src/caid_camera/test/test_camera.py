"""Tests del lector MJPEG y de la calibración, con una ESP32-CAM falsa (sin ROS)."""

import socket
import time

from caid_camera.calib_io import load_calibration, scaled
from caid_camera.fake_esp32cam import serve
from caid_camera.mjpeg import MjpegReader
import cv2
import numpy as np


def _free_port():
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    port = s.getsockname()[1]
    s.close()
    return port


def _frame(value):
    img = np.full((480, 640, 3), value, np.uint8)
    return cv2.imencode('.jpg', img)[1].tobytes()


def test_reader_gets_latest_frames():
    cport, sport = _free_port(), _free_port()
    frames = [_frame(v) for v in (20, 120, 220)]
    _, servers = serve(frames, cport, sport, fps=50.0)
    r = MjpegReader(f'http://127.0.0.1:{sport}/stream')
    r.start()
    try:
        seq, got = 0, []
        t0 = time.time()
        while len(got) < 10 and time.time() - t0 < 5.0:
            jpg, _, seq = r.wait_frame(seq, timeout=1.0)
            if jpg is not None:
                img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                assert img.shape == (480, 640, 3)          # JPEG completo y válido
                got.append(int(img[0, 0, 0]))
        assert len(got) >= 10
        assert set(got) <= {20, 21, 119, 120, 121, 219, 220, 221} | set(range(18, 23))
    finally:
        r.stop()
        for s in servers:
            s.shutdown()


def test_reader_reconnects_after_server_restart():
    cport, sport = _free_port(), _free_port()
    state, servers = serve([_frame(100)], cport, sport, fps=30.0)
    r = MjpegReader(f'http://127.0.0.1:{sport}/stream', timeout=1.0)
    r.start()
    try:
        seq = 0
        jpg, _, seq = r.wait_frame(seq, timeout=3.0)
        assert jpg is not None
        state['stop'] = True              # "se reinicia la cámara": corta el TCP
        for s in servers:
            s.shutdown()
            s.server_close()
        time.sleep(1.5)
        _, servers = serve([_frame(200)], cport, sport, fps=30.0)
        t0 = time.time()
        val = None
        while time.time() - t0 < 10.0:
            jpg, _, seq = r.wait_frame(seq, timeout=1.0)
            if jpg is not None:
                val = int(cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)[0, 0, 0])
                if val > 150:
                    break
        assert val is not None and val > 150
    finally:
        r.stop()
        for s in servers:
            s.shutdown()


def test_on_connect_runs_on_every_reconnect():
    # si la cámara se reinicia pierde vflip/hmirror: hay que reaplicarlos al reconectar
    cport, sport = _free_port(), _free_port()
    state, servers = serve([_frame(100)], cport, sport, fps=30.0)
    calls = []
    r = MjpegReader(f'http://127.0.0.1:{sport}/stream', timeout=1.0,
                    on_connect=lambda: calls.append(time.time()))
    r.start()
    try:
        jpg, _, seq = r.wait_frame(0, timeout=3.0)
        assert jpg is not None and len(calls) == 1
        state['stop'] = True
        for s in servers:
            s.shutdown()
            s.server_close()
        time.sleep(1.5)
        _, servers = serve([_frame(200)], cport, sport, fps=30.0)
        t0 = time.time()
        while len(calls) < 2 and time.time() - t0 < 10.0:
            time.sleep(0.1)
        assert len(calls) == 2
    finally:
        r.stop()
        for s in servers:
            s.shutdown()


def test_control_endpoint():
    import urllib.request
    cport, sport = _free_port(), _free_port()
    state, servers = serve([_frame(50)], cport, sport)
    try:
        urllib.request.urlopen(f'http://127.0.0.1:{cport}/control?var=awb&val=0', timeout=2).read()
        assert state['settings'] == {'awb': 0}
    finally:
        for s in servers:
            s.shutdown()


def test_calibration_scaling(tmp_path):
    p = tmp_path / 'c.yaml'
    p.write_text('image_width: 640\nimage_height: 480\ncamera_name: t\n'
                 'camera_matrix: {rows: 3, cols: 3, data: [490, 0, 320, 0, 490, 240, 0, 0, 1]}\n'
                 'distortion_model: plumb_bob\n'
                 'distortion_coefficients: {rows: 1, cols: 5, data: [0.1, 0, 0, 0, 0]}\n')
    c = load_calibration(str(p))
    assert c.valid and c.K[0] == 490
    half = scaled(c, 320, 240)
    assert half.K[0] == 245 and half.K[2] == 160 and half.K[5] == 120
    assert half.D == c.D                 # la distorsión no depende de la resolución
