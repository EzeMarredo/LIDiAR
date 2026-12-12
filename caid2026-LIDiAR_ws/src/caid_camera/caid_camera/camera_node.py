"""
Nodo de cámara: stream MJPEG de la ESP32-CAM -> topics de imagen de ROS 2.

Publica
    /camera/image_raw             sensor_msgs/Image (bgr8)        QoS sensor data
    /camera/image_raw/compressed  sensor_msgs/CompressedImage     el JPEG tal cual llega
                                  (liviano para grabar rosbags y para el dataset de YOLO)
    /camera/camera_info           sensor_msgs/CameraInfo          calibración de Zhang
    /camera/pan/state             std_msgs/Float32   ángulo actual estimado de la cámara [°]
                                  (+ = izquierda, 0 = adelante), 20 Hz
    /camera/joint_states          sensor_msgs/JointState  camera_pan_joint, para la TF
                                  (joint_state_publisher lo toma por source_list)

Escucha
    /camera/pan/command           std_msgs/Float32   ángulo pedido [°] (+ = izquierda)

Imagen dada vuelta (image.rotate180, se cambia en vivo, p. ej. desde nav_monitor): gira
la imagen 180° en el sensor (vflip y hmirror invertidos respecto de sensor.*). Así una
cámara montada al revés se ve derecha y las flechas mantienen su sentido.

Servo de la cámara (gira izquierda-derecha): se manda por HTTP
(/control?var=servo) y el firmware lo mueve con una rampa de pan.speed_dps; acá se
estima el ángulo con la misma rampa (el servo no informa dónde está), así la TF
de la cámara y las posiciones de cubos y flechas siguen valiendo con la cámara girada.

Contrato con caid_perception (ver README_perception.md):
    header.frame_id = camera_optical_frame
    header.stamp    = instante de llegada - latencia estimada (parámetro)

Al conectarse (y en cada reconexión), aplica a la cámara los ajustes de
'sensor.names' / 'sensor.values'
(exposición, balance de blancos, orientación) por HTTP en /control. Así toda la
configuración vive en caid_params.yaml y no hace falta re-flashear.
"""

import math
import os
import threading
import time
import urllib.parse
import urllib.request

from ament_index_python.packages import get_package_share_directory
from caid_camera.calib_io import Calibration, load_calibration, rotated180, scaled
from caid_camera.mjpeg import MjpegReader
import cv2
import numpy as np
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image, JointState
from std_msgs.msg import Float32, Float32MultiArray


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
        self._running = True
        # ---------- servo de la cámara ----------
        self.pan_enabled = bool(self.declare_parameter('pan.enabled', True).value)
        self.pan_center = float(self.declare_parameter('pan.center_deg', 90.0).value)
        self.rotate180 = bool(self.declare_parameter('image.rotate180', False).value)
        self._sensor = dict(zip(names, values)) if len(names) == len(values) else {}
        self.pan_sign = float(self.declare_parameter('pan.sign', 1.0).value)
        self.pan_limit = float(self.declare_parameter('pan.limit_deg', 90.0).value)
        self.pan_speed = float(self.declare_parameter('pan.speed_dps', 180.0).value)
        self.pan_joint = str(self.declare_parameter('pan.joint', 'camera_pan_joint').value)
        self._pan_limits()
        self.add_on_set_parameters_callback(self._on_set_params)
        self._pan_lock = threading.Lock()
        self._pan_target = 0.0          # pedido [°]
        self._pan_sent = None           # último que la cámara aceptó
        self._pan_goal = 0.0            # hacia donde gira la estimación
        self._pan_est = 0.0             # ángulo estimado ahora [°]
        self._pan_t = time.time()
        self._pan_event = threading.Event()
        if self.pan_enabled:
            self.pub_pan = self.create_publisher(Float32, '/camera/pan/state', 10)
            self.pub_js = self.create_publisher(JointState, '/camera/joint_states', 10)
            self.create_subscription(Float32, '/camera/pan/command', self._on_pan, 10)
            self.create_timer(0.05, self._pan_tick)

        def on_connect():
            self._apply_sensor_settings(names, values)
            if self.rotate180:
                self._apply_rotation()
            if self.pan_enabled:            # la ESP32-CAM pudo reiniciarse: servo al centro
                with self._pan_lock:
                    self._pan_sent = None
                self._pan_event.set()
        self.reader = MjpegReader(self.url, logger=self.get_logger(), on_connect=on_connect)
        self._last_frames, self._last_t = 0, time.time()
        self.create_timer(5.0, self._report)
        # Orden de conexión (11/12): primero la ESP principal, después la ESP32-CAM.
        # Conectando la cámara primero había problemas: se espera a que lleguen datos de
        # la principal (/ultrasonic) y recién ahí se abre el video y se mueve el servo.
        # wait_main_esp_timeout s sin la principal: conecta igual (0 = espera siempre).
        self._cam_started = False
        self._main_esp_seen = False
        wait = bool(self.declare_parameter('wait_main_esp', True).value)
        self._wait_timeout = float(self.declare_parameter('wait_main_esp_timeout', 30.0).value)
        self._wait_t0 = time.time()
        if wait:
            self.get_logger().info('espero a la ESP principal (/ultrasonic) antes de conectar '
                                   'la ESP32-CAM')
            self._sub_main = self.create_subscription(
                Float32MultiArray, '/ultrasonic', self._on_main_esp, qos_profile_sensor_data)
            self._wait_timer = self.create_timer(0.5, self._check_start)
        else:
            self._start_camera()

    # ------------------------------------------------------------ orden de conexión
    def _on_main_esp(self, _msg):
        self._main_esp_seen = True

    def _check_start(self):
        if self._cam_started:
            return
        waited = time.time() - self._wait_t0
        if self._main_esp_seen:
            self.get_logger().info(f'ESP principal conectada ({waited:.1f} s): conecto la '
                                   f'ESP32-CAM')
        elif self._wait_timeout > 0.0 and waited >= self._wait_timeout:
            self.get_logger().warn(f'{waited:.0f} s sin datos de la ESP principal: conecto la '
                                   f'ESP32-CAM igual')
        else:
            return
        self._wait_timer.cancel()
        self.destroy_subscription(self._sub_main)
        self._start_camera()

    def _start_camera(self):
        self._cam_started = True
        if self.pan_enabled:
            threading.Thread(target=self._pan_sender, daemon=True).start()
            self._pan_event.set()           # al arrancar: mirar adelante
        self.reader.start()
        self._worker = threading.Thread(target=self._loop, daemon=True)
        self._worker.start()

    # ------------------------------------------------------------ servo de la cámara
    def _pan_limits(self):
        """El servo va de 0 a 180: con el frente corrido (p. ej. 50) un lado llega menos."""
        ends = sorted(((0.0 - self.pan_center) * self.pan_sign,
                       (180.0 - self.pan_center) * self.pan_sign))
        self.pan_min = max(-self.pan_limit, ends[0])
        self.pan_max = min(self.pan_limit, ends[1])

    def _on_set_params(self, params):
        for p in params:
            if p.name in ('pan.center_deg', 'pan.sign'):
                # calibración en vivo (nav_monitor: "ESTE ES EL FRENTE")
                if p.name == 'pan.center_deg':
                    self.pan_center = float(p.value)
                else:
                    self.pan_sign = 1.0 if float(p.value) >= 0.0 else -1.0
                self._pan_limits()
                with self._pan_lock:
                    self._pan_sent = None           # reenviar con el centro nuevo
                self._pan_event.set()
                self.get_logger().info(f'cámara: frente = servo {self.pan_center:.0f}°, '
                                       f'gira de {self.pan_min:+.0f}° a {self.pan_max:+.0f}°')
            if p.name == 'image.rotate180':
                self.rotate180 = bool(p.value)
                threading.Thread(target=self._apply_rotation, daemon=True).start()
        return SetParametersResult(successful=True)

    def _apply_rotation(self):
        """Aplica vflip y hmirror según sensor.* e image.rotate180 (180°: los dos al revés)."""
        flip = 1 if self.rotate180 else 0
        for name in ('vflip', 'hmirror'):
            val = int(self._sensor.get(name, 0)) ^ flip
            q = urllib.parse.urlencode({'var': name, 'val': val})
            try:
                with urllib.request.urlopen(f'{self.control_url}/control?{q}', timeout=2.0) as r:
                    r.read()
            except Exception as e:  # noqa: B902
                self.get_logger().warn(f'no se pudo dar vuelta la imagen ({name}): {e}')
                return
        self.get_logger().info(f'imagen {"girada 180°" if self.rotate180 else "normal"}')

    def _on_pan(self, msg):
        deg = float(msg.data)
        if not math.isfinite(deg):
            return
        deg = max(self.pan_min, min(self.pan_max, deg))   # lo que el servo puede
        with self._pan_lock:
            self._pan_target = deg
        self._pan_event.set()

    def _pan_sender(self):
        """Manda el ángulo pedido por HTTP (en otro hilo: no traba el nodo)."""
        while self._running:
            self._pan_event.wait(timeout=1.0)
            self._pan_event.clear()
            with self._pan_lock:
                target, sent = self._pan_target, self._pan_sent
            if sent is not None and abs(target - sent) < 0.5:
                continue
            servo = int(round(self.pan_center + self.pan_sign * target))
            q = urllib.parse.urlencode({'var': 'servo', 'val': max(0, min(180, servo))})
            try:
                with urllib.request.urlopen(f'{self.control_url}/control?{q}', timeout=1.0) as r:
                    r.read()
                with self._pan_lock:
                    self._advance_pan(time.time())
                    self._pan_sent = self._pan_goal = target
            except Exception as e:  # noqa: B902
                self.get_logger().warn(f'servo de la cámara: {e}', throttle_duration_sec=5.0)
                time.sleep(0.5)
                self._pan_event.set()           # reintenta

    def _advance_pan(self, now):
        """Estimación del ángulo: la rampa del firmware (pan.speed_dps) hacia el pedido."""
        step = self.pan_speed * max(0.0, now - self._pan_t)
        d = self._pan_goal - self._pan_est
        self._pan_est += max(-step, min(step, d))
        self._pan_t = now

    def _pan_tick(self):
        with self._pan_lock:
            self._advance_pan(time.time())
            est = self._pan_est
        self.pub_pan.publish(Float32(data=float(est)))
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = [self.pan_joint]
        js.position = [math.radians(est)]
        self.pub_js.publish(js)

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
            if cal.valid and self.rotate180:
                cal = rotated180(cal, w, h)          # el centro óptico también se espeja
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
        state = ('esperando a la ESP principal' if not self._cam_started
                 else 'conectado' if self.reader.connected else 'SIN CONEXIÓN')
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
