<<<<<<< HEAD
#!/usr/bin/env python3
"""
CAID 2026 - Nodo ROS 2 que recibe el stream MJPEG de la ESP32-CAM.

Publica:
    camera/image_raw             sensor_msgs/Image            (solo si hay suscriptores)
    camera/image_raw/compressed  sensor_msgs/CompressedImage  (el JPEG tal cual llega, sin recomprimir)

Parametros principales:
    stream_url          URL del stream, por ejemplo http://192.168.4.1/stream
    frame_id            frame del header (default: esp32cam)
    publish_raw         publicar sensor_msgs/Image (default: true)
    publish_compressed  publicar sensor_msgs/CompressedImage (default: true)
    timeout             segundos sin datos antes de reconectar (default: 5.0)
    reconnect_delay     espera entre reintentos (default: 2.0)

Un solo archivo: contiene el lector MJPEG (MjpegClient) y el nodo ROS 2.
Se puede correr suelto:
    python3 camera_stream_node.py --ros-args -p stream_url:=http://<IP>/stream
"""


import threading
import time
import urllib.request

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image


# ======================= Lector MJPEG (sin ROS) =======================
SOI = b"\xff\xd8"
EOI = b"\xff\xd9"
MAX_BUFFER = 2 * 1024 * 1024  # si se acumula mas que esto sin cerrar un JPEG, se descarta


class MjpegClient:
    def __init__(self, url, timeout=5.0, reconnect_delay=2.0, log=None):
        self.url = url
        self.timeout = float(timeout)
        self.reconnect_delay = float(reconnect_delay)
        self._log = log or (lambda level, msg: None)

        self._cond = threading.Condition()
        self._latest = None
        self._seq = 0
        self._running = False
        self._thread = None
        self.connected = False

    # ------------------------------------------------------------------ API
    def start(self):
        if self._thread is not None:
            return
        self._running = True
        self._thread = threading.Thread(target=self._run, name="mjpeg-client", daemon=True)
        self._thread.start()

    def stop(self):
        self._running = False
        with self._cond:
            self._cond.notify_all()
        if self._thread is not None:
            self._thread.join(timeout=self.timeout + 1.0)
            self._thread = None

    def wait_frame(self, last_seq, timeout=1.0):
        """Espera un frame mas nuevo que last_seq.

        Devuelve (seq, jpeg_bytes), o (last_seq, None) si vencio el timeout.
        """
        with self._cond:
            if self._seq == last_seq and self._running:
                self._cond.wait(timeout)
            if self._seq != last_seq and self._latest is not None:
                return self._seq, self._latest
            return last_seq, None

    # ------------------------------------------------------------- internos
    def _publish(self, jpeg):
        with self._cond:
            self._latest = jpeg
            self._seq += 1
            self._cond.notify_all()

    def _run(self):
        while self._running:
            try:
                self._log("info", f"Conectando a {self.url}")
                req = urllib.request.Request(self.url, headers={"User-Agent": "caid-ros2"})
                with urllib.request.urlopen(req, timeout=self.timeout) as resp:
                    self.connected = True
                    self._log("info", "Stream conectado")
                    self._read_stream(resp)
            except Exception as ex:  # red caida, timeout, reset, etc.
                self._log("warn", f"Stream interrumpido: {ex}")
            finally:
                self.connected = False
            if self._running:
                time.sleep(self.reconnect_delay)

    def _read_stream(self, resp):
        buf = bytearray()
        while self._running:
            # read1 devuelve lo que haya disponible sin esperar a llenar el tamaño pedido
            chunk = resp.read1(65536)
            if not chunk:
                raise ConnectionError("el servidor cerro el stream")
            buf += chunk

            while True:
                start = buf.find(SOI)
                if start < 0:
                    # sin inicio de JPEG: descartar, pero guardar un posible 0xFF cortado
                    del buf[:-1]
                    break
                end = buf.find(EOI, start + 2)
                if end < 0:
                    if start > 0:
                        del buf[:start]
                    break
                self._publish(bytes(buf[start:end + 2]))
                del buf[:end + 2]

            if len(buf) > MAX_BUFFER:
                self._log("warn", "Buffer desbordado sin cerrar un JPEG, descartando")
                buf.clear()


# ============================ Nodo ROS 2 ============================
class Esp32CamStreamNode(Node):
    def __init__(self):
        super().__init__("esp32cam_stream")

        self.declare_parameter("stream_url", "http://192.168.100.100/stream")
        self.declare_parameter("frame_id", "esp32cam")
        self.declare_parameter("image_topic", "camera/image_raw")
        self.declare_parameter("compressed_topic", "camera/image_raw/compressed")
        self.declare_parameter("publish_raw", True)
        self.declare_parameter("publish_compressed", True)
        self.declare_parameter("timeout", 5.0)
        self.declare_parameter("reconnect_delay", 2.0)

        url = self.get_parameter("stream_url").value
        self.frame_id = self.get_parameter("frame_id").value

        self.bridge = CvBridge()
        self.pub_raw = None
        self.pub_comp = None
        if self.get_parameter("publish_raw").value:
            self.pub_raw = self.create_publisher(
                Image, self.get_parameter("image_topic").value, 10)
        if self.get_parameter("publish_compressed").value:
            self.pub_comp = self.create_publisher(
                CompressedImage, self.get_parameter("compressed_topic").value, 10)

        self.client = MjpegClient(
            url,
            timeout=self.get_parameter("timeout").value,
            reconnect_delay=self.get_parameter("reconnect_delay").value,
            log=self._client_log,
        )
        self.client.start()

        self._running = True
        self._frames = 0
        self._t0 = time.time()
        self._thread = threading.Thread(target=self._publish_loop, daemon=True)
        self._thread.start()

        self.get_logger().info(f"Nodo iniciado, stream: {url}")

    def _client_log(self, level, msg):
        getattr(self.get_logger(), "warning" if level == "warn" else "info")(msg)

    def _publish_loop(self):
        seq = 0
        while self._running and rclpy.ok():
            seq, jpeg = self.client.wait_frame(seq, timeout=1.0)
            if jpeg is None:
                continue

            stamp = self.get_clock().now().to_msg()

            if self.pub_comp is not None:
                cmsg = CompressedImage()
                cmsg.header.stamp = stamp
                cmsg.header.frame_id = self.frame_id
                cmsg.format = "jpeg"
                cmsg.data = jpeg
                self.pub_comp.publish(cmsg)

            # Decodificar solo si alguien escucha el topic crudo (ahorra CPU)
            if self.pub_raw is not None and self.pub_raw.get_subscription_count() > 0:
                frame = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
                if frame is None:
                    self.get_logger().warning("JPEG corrupto, frame descartado")
                    continue
                msg = self.bridge.cv2_to_imgmsg(frame, encoding="bgr8")
                msg.header.stamp = stamp
                msg.header.frame_id = self.frame_id
                self.pub_raw.publish(msg)

            self._report_fps()

    def _report_fps(self):
        self._frames += 1
        now = time.time()
        if now - self._t0 >= 5.0:
            self.get_logger().info(f"~{self._frames / (now - self._t0):.1f} fps")
            self._frames = 0
            self._t0 = now

    def destroy_node(self):
        self._running = False
        self.client.stop()
        if self._thread.is_alive():
            self._thread.join(timeout=2.0)
=======
"""
Nodo de cámara: stream MJPEG de la ESP32-CAM -> topics de imagen de ROS 2.

Publica
    /camera/image_raw             sensor_msgs/Image (bgr8)        QoS sensor data
    /camera/image_raw/compressed  sensor_msgs/CompressedImage     el JPEG tal cual llega
                                  (liviano para grabar rosbags y para el dataset de YOLO)
    /camera/camera_info           sensor_msgs/CameraInfo          calibración de Zhang

Contrato con caid_perception (ver README_perception.md):
    header.frame_id = camera_optical_frame
    header.stamp    = instante de llegada - latencia estimada (parámetro)

Al conectarse (y en cada reconexión), aplica a la cámara los ajustes de
'sensor.names' / 'sensor.values'
(exposición, balance de blancos, orientación) por HTTP en /control. Así toda la
configuración vive en caid_params.yaml y no hace falta re-flashear.
"""

import os
import threading
import time
import urllib.parse
import urllib.request

from ament_index_python.packages import get_package_share_directory
from caid_camera.calib_io import Calibration, load_calibration, scaled
from caid_camera.mjpeg import MjpegReader
import cv2
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image


def resolve_path(path: str) -> str:
    """
    Resuelve 'package://<paquete>/<ruta>' a la carpeta share del paquete.

    Así el YAML del repo no tiene rutas de una PC en particular (/home/...).
    También acepta '~' y rutas absolutas comunes.
    """
    prefix = 'package://'
    if path.startswith(prefix):
        pkg, _, rel = path[len(prefix):].partition('/')
        return os.path.join(get_package_share_directory(pkg), rel)
    return os.path.expanduser(path)


class CameraNode(Node):

    def __init__(self):
        super().__init__('camera_node')
        self.url = self.declare_parameter('url', 'http://172.16.0.113:81/stream').value
        self.control_url = self.declare_parameter('control_url', 'http://172.16.0.113').value
        self.frame_id = self.declare_parameter('frame_id', 'camera_optical_frame').value
        calib_file = resolve_path(self.declare_parameter('camera_info_file', '').value)
        self.latency = float(self.declare_parameter('latency_s', 0.0).value)
        self.pub_compressed = bool(self.declare_parameter('publish_compressed', True).value)
        names = list(self.declare_parameter('sensor.names', ['']).value)
        values = list(self.declare_parameter('sensor.values', [0]).value)

        self.calib = Calibration()
        if calib_file:
            try:
                self.calib = load_calibration(calib_file)
                self.get_logger().info(f'calibración: {calib_file}')
                if 'APROX' in self.calib.name.upper():
                    self.get_logger().warn('calibración APROXIMADA: las posiciones en metros '
                                           'son orientativas hasta calibrar esta cámara')
            except (OSError, KeyError, ValueError) as e:
                self.get_logger().error(f'no se pudo leer {calib_file}: {e}')
        if not self.calib.valid:
            self.get_logger().warn('sin calibración: camera_info con K = 0 '
                                   '(percepción publicará position_valid = false)')

        self.pub_img = self.create_publisher(Image, '/camera/image_raw', qos_profile_sensor_data)
        self.pub_jpg = self.create_publisher(CompressedImage, '/camera/image_raw/compressed',
                                             qos_profile_sensor_data)
        self.pub_info = self.create_publisher(CameraInfo, '/camera/camera_info',
                                              qos_profile_sensor_data)

        # Los ajustes (orientación, exposición...) viven en la RAM del sensor: si la
        # ESP32-CAM se reinicia (brownout, corte) vuelven a los valores del firmware.
        # Por eso se reaplican en CADA conexión al stream, no solo al arrancar el nodo.
        # Con la orientación es crítico: una imagen espejada invierte las flechas.
        self.reader = MjpegReader(
            self.url, logger=self.get_logger(),
            on_connect=lambda: self._apply_sensor_settings(names, values))
        self.reader.start()
        self._running = True
        self._worker = threading.Thread(target=self._loop, daemon=True)
        self._worker.start()
        self._last_frames, self._last_t = 0, time.time()
        self.create_timer(5.0, self._report)

    # ------------------------------------------------------------ ajustes del sensor
    def _apply_sensor_settings(self, names, values):
        if len(names) != len(values):
            self.get_logger().error('sensor.names y sensor.values tienen distinto largo')
            return
        for name, val in zip(names, values):
            if not name:
                continue              # valor por defecto (['']): no hay ajustes que mandar
            q = urllib.parse.urlencode({'var': name, 'val': int(val)})
            try:
                with urllib.request.urlopen(f'{self.control_url}/control?{q}', timeout=2.0) as r:
                    r.read()
                self.get_logger().info(f'cámara: {name} = {val}')
            except Exception as e:  # noqa: B902
                self.get_logger().warn(f'no se pudo aplicar {name}={val}: {e}')

    # ------------------------------------------------------------ publicación
    def _loop(self):
        seq = 0
        warned_size = False
        while self._running and rclpy.ok():
            jpg, t_arrival, seq_new = self.reader.wait_frame(seq, timeout=1.0)
            if jpg is None:
                continue
            seq = seq_new
            img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                continue                       # JPEG cortado: se descarta
            h, w = img.shape[:2]
            stamp = (Time(seconds=t_arrival, clock_type=self.get_clock().clock_type)
                     - Duration(seconds=self.latency)).to_msg()

            msg = Image()
            msg.header.stamp, msg.header.frame_id = stamp, self.frame_id
            msg.height, msg.width, msg.encoding = h, w, 'bgr8'
            msg.is_bigendian, msg.step = 0, w * 3
            msg.data = img.tobytes()
            self.pub_img.publish(msg)

            if self.pub_compressed:
                cm = CompressedImage()
                cm.header.stamp, cm.header.frame_id = stamp, self.frame_id
                cm.format = 'jpeg'
                cm.data = jpg
                self.pub_jpg.publish(cm)

            cal = self.calib
            if cal.valid and (cal.width, cal.height) != (w, h):
                if not warned_size:
                    self.get_logger().warn(f'calibración {cal.width}x{cal.height} pero llega '
                                           f'{w}x{h}: se escala K (recalibrar si cambia el FOV)')
                    warned_size = True
                cal = scaled(cal, w, h)
            self.pub_info.publish(self._info_msg(cal, w, h, stamp))

    def _info_msg(self, cal: Calibration, w, h, stamp) -> CameraInfo:
        ci = CameraInfo()
        ci.header.stamp, ci.header.frame_id = stamp, self.frame_id
        ci.width, ci.height = w, h
        ci.distortion_model = cal.distortion_model
        ci.k, ci.d, ci.r, ci.p = cal.K, cal.D, cal.R, cal.P
        return ci

    def _report(self):
        now = time.time()
        fps = (self.reader.frames - self._last_frames) / (now - self._last_t)
        self._last_frames, self._last_t = self.reader.frames, now
        state = 'conectado' if self.reader.connected else 'SIN CONEXIÓN'
        self.get_logger().info(f'{state} | {fps:.1f} fps')

    def destroy_node(self):
        self._running = False
        self.reader.stop()
>>>>>>> fa922c7 (cambios en motores y encoders)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
<<<<<<< HEAD
    node = Esp32CamStreamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
=======
    node = CameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
>>>>>>> fa922c7 (cambios en motores y encoders)
