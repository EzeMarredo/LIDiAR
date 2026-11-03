"""
Nodo de percepción: cubos, flechas y depósitos a partir de la ESP32-CAM.

Entradas
    /camera/image_raw      sensor_msgs/Image       (best effort)
    /camera/camera_info    sensor_msgs/CameraInfo  (calibración Zhang)
    TF  ground_frame <- frame óptico de la cámara  (lo publica robot_state_publisher)

Salidas
    /perception/cube       CubeDetection        UN mensaje por cubo visto, el más cercano
                                                al final (contrato con navigation_node);
                                                found = false si en el cuadro no hay ninguno
    /perception/cubes      CubeDetectionArray   todos los cubos del cuadro
    /perception/arrows     ArrowDetectionArray  solo flechas CONFIRMADAS (k de n)
    /perception/deposit    DepositDetection     el depósito más grande visible
    /perception/debug_image sensor_msgs/Image   dibujo para RViz / rqt_image_view

Toda la lógica está en módulos sin ROS (colors, cubes, arrows, tracking,
ground_projection, deposits) que se testean con pytest. Este archivo solo
traduce mensajes y parámetros.
"""

import sys
from typing import List, Optional

from caid_interfaces.msg import (ArrowDetection, ArrowDetectionArray, CubeDetection,
                                 CubeDetectionArray, DepositDetection)
from caid_perception.arrows import ArrowParams, detect_arrows
from caid_perception.colors import colors_from_flat, DEFAULT_COLORS, flatten
from caid_perception.cubes import CubeCandidate, CubeParams, detect_cubes
from caid_perception.deposits import DepositParams, detect_deposits
from caid_perception.ground_projection import GroundProjector, quat_to_rot
from caid_perception.tracking import ArrowTracker, TrackerParams
import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Header
import tf2_ros

DRAW = {'red': (0, 0, 255), 'green': (0, 200, 0), 'blue': (255, 80, 0)}
DIR_TXT = {0: 'ADEL', 1: 'IZQ', 2: 'DER', 3: 'ATRAS', 255: '?'}


def _iou(a, b) -> float:
    ax, ay, aw, ah = a
    bx, by, bw, bh = b
    ix = max(0, min(ax + aw, bx + bw) - max(ax, bx))
    iy = max(0, min(ay + ah, by + bh) - max(ay, by))
    inter = ix * iy
    union = aw * ah + bw * bh - inter
    return inter / union if union > 0 else 0.0


def _cube_range(c: CubeCandidate) -> float:
    """
    Distancia horizontal al cubo.

    Sin posición cuenta como el más cercano: casi siempre es un cubo cortado por el
    borde de la imagen o pegado a la cámara (por ejemplo, el que está en la pinza).
    """
    if c.position is None:
        return 0.0
    return float(np.hypot(c.position[0], c.position[1]))


def _hdr(img_header, frame_id: str) -> Header:
    """
    Header NUEVO con el stamp de la imagen.

    Ojo: en rclpy 'a.header = b.header' no copia, comparte el objeto; si
    después se cambia frame_id se estaría modificando el header de la imagen.
    """
    return Header(stamp=img_header.stamp, frame_id=frame_id)


class PerceptionNode(Node):

    def __init__(self):
        super().__init__('perception_node')

        # ---------------- parámetros ----------------
        names = list(self.declare_parameter('colors', ['red', 'green', 'blue']).value)
        flat = {n: list(self.declare_parameter(f'hsv.{n}', flatten(DEFAULT_COLORS.get(n, []))
                                               ).value) for n in names}
        self.colors = colors_from_flat(names, flat)

        self.cube_p = self._fill(CubeParams(), 'cube')
        self.arrow_p = self._fill(ArrowParams(), 'arrow')
        self.dep_p = self._fill(DepositParams(), 'deposit')
        self.tracker = ArrowTracker(self._fill(TrackerParams(), 'tracker'))
        self.deposit_enabled = bool(self.declare_parameter('deposit.enabled', True).value)

        self.ground_frame = self.declare_parameter('ground_frame', 'base_footprint').value
        self.output_frame = self.declare_parameter('output_frame', 'base_link').value
        self.publish_debug = bool(self.declare_parameter('publish_debug', True).value)
        self.blur_px = int(self.declare_parameter('blur_px', 3).value)

        t_img = self.declare_parameter('topics.image', '/camera/image_raw').value
        t_info = self.declare_parameter('topics.camera_info', '/camera/camera_info').value

        # ---------------- ROS I/O ----------------
        self.bridge = CvBridge()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.K: Optional[np.ndarray] = None
        self.D: Optional[np.ndarray] = None
        self._warned_tf = False

        self.create_subscription(Image, t_img, self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, t_info, self.on_info, qos_profile_sensor_data)

        self.pub_cube = self.create_publisher(CubeDetection, '/perception/cube', 10)
        self.pub_cubes = self.create_publisher(CubeDetectionArray, '/perception/cubes', 10)
        self.pub_arrows = self.create_publisher(ArrowDetectionArray, '/perception/arrows', 10)
        self.pub_dep = self.create_publisher(DepositDetection, '/perception/deposit', 10)
        self.pub_dbg = self.create_publisher(Image, '/perception/debug_image', 1)
        self.get_logger().info(f'colores: {[c.name for c in self.colors]}')

    # Declara un parámetro por cada campo del dataclass, con su valor por defecto.
    def _fill(self, obj, prefix):
        for name, val in vars(obj).items():
            setattr(obj, name, type(val)(self.declare_parameter(f'{prefix}.{name}', val).value))
        return obj

    # ---------------- callbacks ----------------
    def on_info(self, msg: CameraInfo):
        K = np.array(msg.k, float).reshape(3, 3)
        if K[0, 0] <= 0:
            return       # camera_info vacío (cámara sin calibrar)
        self.K, self.D = K, np.array(msg.d, float)

    def _projector(self, cam_frame: str) -> Optional[GroundProjector]:
        if self.K is None:
            return None
        try:
            tf = self.tf_buffer.lookup_transform(self.ground_frame, cam_frame, Time())
        except (tf2_ros.LookupException, tf2_ros.ExtrapolationException,
                tf2_ros.ConnectivityException) as e:
            if not self._warned_tf:
                self.get_logger().warn(f'sin TF {self.ground_frame}<-{cam_frame}: {e}')
                self._warned_tf = True
            return None
        q = tf.transform.rotation
        t = tf.transform.translation
        return GroundProjector(self.K, self.D, quat_to_rot(q.x, q.y, q.z, q.w),
                               np.array([t.x, t.y, t.z]))

    def _to_output(self, p_ground: np.ndarray):
        """Pasa un punto del frame del piso al frame de salida (base_link)."""
        if self.output_frame == self.ground_frame:
            return p_ground
        try:
            tf = self.tf_buffer.lookup_transform(self.output_frame, self.ground_frame, Time())
        except tf2_ros.TransformException:
            return None
        q, t = tf.transform.rotation, tf.transform.translation
        return quat_to_rot(q.x, q.y, q.z, q.w) @ p_ground + np.array([t.x, t.y, t.z])

    def on_image(self, msg: Image):
        bgr = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        if self.blur_px > 1:
            # el JPEG de la OV2640 tiene bloques 8x8: un blur chico estabiliza el HSV
            bgr = cv2.GaussianBlur(bgr, (self.blur_px | 1, self.blur_px | 1), 0)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        proj = self._projector(msg.header.frame_id)

        arrows_raw = detect_arrows(hsv, self.colors, self.arrow_p)
        confirmed = self.tracker.update(arrows_raw)
        cubes = detect_cubes(hsv, self.colors, self.cube_p, proj)
        # un blob que es flecha no puede ser cubo
        cubes = [c for c in cubes
                 if all(_iou((c.u, c.v, c.w, c.h), (a.u, a.v, a.w, a.h)) < 0.3
                        for a in arrows_raw)]
        deposits = []
        if self.deposit_enabled:
            deposits = detect_deposits(hsv, self.colors, self.dep_p, proj)

        self._publish_cubes(msg, cubes)
        self._publish_arrows(msg, confirmed, proj)
        self._publish_deposit(msg, deposits)
        if self.publish_debug and self.pub_dbg.get_subscription_count() > 0:
            self._publish_debug(msg, bgr, cubes, confirmed, arrows_raw)

    # ---------------- publicación ----------------
    def _cube_msg(self, header, c: Optional[CubeCandidate]) -> CubeDetection:
        m = CubeDetection()
        m.header = _hdr(header, self.output_frame)   # stamp de la IMAGEN, no now()
        m.found = c is not None
        m.color = ''
        if c is None:
            return m
        m.color = c.color
        m.u, m.v, m.width, m.height = int(c.u), int(c.v), int(c.w), int(c.h)
        m.confidence = float(c.confidence)
        if c.position is not None:
            p = self._to_output(c.position)
            if p is not None:
                m.position_valid = True
                m.position.x, m.position.y, m.position.z = (float(v) for v in p)
        return m

    def _publish_cubes(self, img_msg, cubes: List[CubeCandidate]):
        arr = CubeDetectionArray()
        arr.header = _hdr(img_msg.header, self.output_frame)
        arr.cubes = [self._cube_msg(img_msg.header, c) for c in cubes]
        self.pub_cubes.publish(arr)
        if not cubes:
            self.pub_cube.publish(self._cube_msg(img_msg.header, None))
        # del más lejano al más cercano: el último mensaje del cuadro es el cubo más
        # cercano (manipulation guarda solo el último para verificar el agarre)
        for c in sorted(cubes, key=_cube_range, reverse=True):
            self.pub_cube.publish(self._cube_msg(img_msg.header, c))

    def _arrow_position(self, shape, proj):
        """Punto de la flecha en el frame de salida, medido por el tamaño de la punta."""
        if proj is None or not shape.head_ok:
            return None
        p, keep = self.arrow_p, 1.0 - shape.head_frac
        pg = proj.from_arrow_head(shape.head_apex, shape.head_left, shape.head_right,
                                  width=keep * p.head_width_mm / 1000.0,
                                  length=keep * p.head_len_mm / 1000.0)
        return None if pg is None else self._to_output(pg)

    def _publish_arrows(self, img_msg, confirmed, proj=None):
        arr = ArrowDetectionArray()
        arr.header = _hdr(img_msg.header, self.output_frame)
        for ca in confirmed:
            c = ca.candidate
            a = ArrowDetection()
            a.direction = ca.direction
            a.angle = float(c.shape.angle)
            a.color = c.color
            a.segments = ca.length_class
            a.tip_fraction = float(c.shape.tip_fraction)
            a.u, a.v, a.width, a.height = int(c.u), int(c.v), int(c.w), int(c.h)
            # en la pared, no en el piso: la distancia sale del tamaño de la punta
            W, H = img_msg.width, img_msg.height
            cut = c.u <= 2 or c.v <= 2 or c.u + c.w >= W - 2 or c.v + c.h >= H - 2
            pos = None if cut else self._arrow_position(c.shape, proj)
            a.position_valid = pos is not None
            if pos is not None:
                a.position.x, a.position.y, a.position.z = (float(v) for v in pos)
            a.confidence = float(ca.confidence)
            arr.arrows.append(a)
        self.pub_arrows.publish(arr)

    def _publish_deposit(self, img_msg, deposits):
        m = DepositDetection()
        m.header = _hdr(img_msg.header, self.output_frame)
        m.found = bool(deposits)
        if deposits:
            d = deposits[0]
            m.deposit_id, m.color = d.deposit_id, d.color
            m.u, m.v, m.width, m.height = int(d.u), int(d.v), int(d.w), int(d.h)
            m.confidence = float(d.confidence)
            if d.position is not None:
                p = self._to_output(d.position)
                if p is not None:
                    m.position_valid = True
                    m.position.x, m.position.y, m.position.z = (float(v) for v in p)
        self.pub_dep.publish(m)

    def _publish_debug(self, img_msg, bgr, cubes, confirmed, arrows_raw):
        img = bgr.copy()
        for a in arrows_raw:                     # crudas: finas
            col = DRAW.get(a.color, (200, 200, 200))
            cv2.rectangle(img, (a.u, a.v), (a.u + a.w, a.v + a.h), col, 1)
        for ca in confirmed:                     # confirmadas: gruesas + texto
            c = ca.candidate
            col = DRAW.get(c.color, (255, 255, 255))
            cv2.rectangle(img, (c.u, c.v), (c.u + c.w, c.v + c.h), col, 2)
            cv2.arrowedLine(img, tuple(int(v) for v in c.shape.base_mid),
                            tuple(int(v) for v in c.shape.apex), col, 2, tipLength=0.3)
            label = f'{DIR_TXT[ca.direction]} L{ca.length_class} f={c.shape.tip_fraction:.2f}'
            cv2.putText(img, label, (c.u, max(12, c.v - 4)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, col, 1)
        for c in cubes:
            col = DRAW.get(c.color, (255, 255, 255))
            cv2.rectangle(img, (c.u, c.v), (c.u + c.w, c.v + c.h), col, 2)
            txt = f'{c.color} {c.confidence:.2f}'
            if c.position is not None:
                txt += f' ({c.position[0]:.2f},{c.position[1]:.2f})'
            cv2.putText(img, txt, (c.u, c.v + c.h + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, col, 1)
        out = self.bridge.cv2_to_imgmsg(img, 'bgr8')
        out.header = _hdr(img_msg.header, img_msg.header.frame_id)
        self.pub_dbg.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = PerceptionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print('[perception_node] cerrado con Ctrl+C', file=sys.stderr)
    except ExternalShutdownException:
        # rclpy convierte SIGINT/SIGTERM en un apagado "limpio" (código 0):
        # sin este aviso el nodo desaparecía sin dejar rastro en la terminal
        print('[perception_node] cerrado por una señal de apagado (SIGINT/SIGTERM)',
              file=sys.stderr)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
