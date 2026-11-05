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
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
