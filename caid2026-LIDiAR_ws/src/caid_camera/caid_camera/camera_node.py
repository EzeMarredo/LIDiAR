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
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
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
