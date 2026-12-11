"""
Nodo de percepción: cubos, flechas y depósitos a partir de la ESP32-CAM.

Entradas
    /camera/image_raw      sensor_msgs/Image       (best effort)
    /camera/camera_info    sensor_msgs/CameraInfo  (calibración Zhang)
    TF  ground_frame <- frame óptico de la cámara  (lo publica robot_state_publisher)

Entrada alternativa (por defecto): /camera/image_raw/compressed (el JPEG, ~40 KB).
    La imagen sin comprimir (~900 KB) en best effort se pierde entera si se pierde un
    solo fragmento: con la comprimida llegan todos los cuadros.

Salidas
    /perception/cube       CubeDetection        UN mensaje por cubo visto, el más cercano
                                                al final (contrato con navigation_node);
                                                found = false si en el cuadro no hay ninguno
    /perception/cubes      CubeDetectionArray   todos los cubos del cuadro
    /perception/arrows     ArrowDetectionArray  solo flechas CONFIRMADAS (k de n)
    /perception/deposit    DepositDetection     el depósito más grande visible
    /perception/debug_image sensor_msgs/Image   dibujo para RViz / rqt_image_view

Detector (parámetro 'detector'):
    hsv   cubos y flechas por color + geometría (módulos cubes, arrows)
    yolo  HÍBRIDO: YOLO encuentra y clasifica (recuadro, tipo y color); la geometría
          calcula dentro del recuadro el sentido de la flecha y la distancia al cubo
          (módulo yolo_detector). Si el modelo no carga, sigue con hsv.
    Los depósitos siempre van por color (el modelo no tiene esa clase).

Toda la lógica está en módulos sin ROS (colors, cubes, arrows, tracking,
ground_projection, deposits, yolo_detector) que se testean con pytest. Este archivo
solo traduce mensajes y parámetros.
"""

import sys
import time
from typing import List, Optional

from caid_interfaces.msg import (ArrowDetection, ArrowDetectionArray, CubeDetection,
                                 CubeDetectionArray, DepositDetection)
from caid_perception.arrows import ArrowParams, detect_arrows
from caid_perception.colors import colors_from_flat, DEFAULT_COLORS, flatten
from caid_perception.cubes import CubeCandidate, CubeParams, detect_cubes
from caid_perception.deposits import (complete_strip, DepositParams, detect_deposits,
                                      detect_strip_deposits, one_basket, whole_basket)
from caid_perception.ground_projection import GroundProjector, quat_to_rot
from caid_perception.tracking import ArrowTracker, TrackerParams
from caid_perception.yolo_detector import (baskets_from_cubes, big_cubes_to_baskets,
                                           cube_groups_to_baskets,
                                           HybridParams, KptTipVote,
                                           resolve_model_path, yolo_arrows, yolo_cubes,
                                           yolo_deposits, YoloDetector)
import cv2
from cv_bridge import CvBridge
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, Image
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

        # ---------------- detector: hsv (por color) | yolo (YOLO + geometría) ----------------
        self.detector = str(self.declare_parameter('detector', 'hsv').value)
        self.max_age = float(self.declare_parameter('max_image_age', 0.3).value)
        self.hybrid_p = self._fill(HybridParams(), 'yolo.hybrid')
        self.kpt_vote = KptTipVote()
        self.yolo = None
        if self.detector == 'yolo':
            path = resolve_model_path(str(self.declare_parameter(
                'yolo.model', 'package://caid_perception/models/best.onnx').value))
            try:
                self.yolo = YoloDetector(
                    path, conf=float(self.declare_parameter('yolo.conf', 0.35).value),
                    iou=float(self.declare_parameter('yolo.iou', 0.5).value),
                    threads=int(self.declare_parameter('yolo.threads', 0).value),
                    # el canasto en el piso sale con poca confianza: umbral propio
                    class_conf={'caja': float(self.declare_parameter(
                        'yolo.basket_conf', 0.15).value)})
                where = getattr(self.yolo, 'where', '?')
                self.get_logger().info(
                    f'detector YOLO híbrido: {path} ({self.yolo.imgsz} px, {where})')
            except Exception as e:  # noqa: B902
                self.get_logger().error(f'no se pudo cargar YOLO ({e}): sigo con HSV')
        else:
            self.get_logger().info('detector HSV (por color)')
        # estadísticas para el log periódico
        self._n_frames = 0
        self._n_stale = 0
        self._yolo_ms = 0.0
        self._n_dep_yolo = self._n_dep_color = 0    # cuadros con canasto (YOLO / color)
        self.dep_group_colors = int(self.declare_parameter('deposit.cube_group_colors', 3).value)
        # cubo 2 cm, zona del canasto 11.3 cm: un "cubo" más ancho que esto es el canasto
        self.dep_zone_min_w = float(self.declare_parameter('deposit.zone_min_width', 0.06).value)
        self.dep_strip = bool(self.declare_parameter('deposit.strip_fallback', True).value)
        # canasto: azul | verde | rojo; viendo dos zonas se calcula la tercera
        self.dep_complete = bool(self.declare_parameter('deposit.complete_strip', True).value)
        self.dep_order = [str(c) for c in self.declare_parameter(
            'deposit.strip_order', ['blue', 'green', 'red']).value]
        self.create_timer(5.0, self._report)

        # alcance de las posiciones (cubos y flechas); antes fijo en 2.5 m
        self.max_range = float(self.declare_parameter('max_range', 4.0).value)
        self.ground_frame = self.declare_parameter('ground_frame', 'base_footprint').value
        self.output_frame = self.declare_parameter('output_frame', 'base_link').value
        self.publish_debug = bool(self.declare_parameter('publish_debug', True).value)
        self.blur_px = int(self.declare_parameter('blur_px', 3).value)

        t_img = self.declare_parameter('topics.image', '/camera/image_raw').value
        # true: se recibe el JPEG (topics.image + '/compressed') y se descomprime acá
        self.use_compressed = bool(self.declare_parameter('topics.compressed', True).value)
        t_info = self.declare_parameter('topics.camera_info', '/camera/camera_info').value

        # ---------------- ROS I/O ----------------
        self.bridge = CvBridge()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.K: Optional[np.ndarray] = None
        self.D: Optional[np.ndarray] = None
        self._warned_tf = False

        if self.use_compressed:
            self.create_subscription(CompressedImage, t_img + '/compressed',
                                     self.on_compressed, qos_profile_sensor_data)
            self.get_logger().info(f'imagen: {t_img}/compressed (JPEG)')
        else:
            self.create_subscription(Image, t_img, self.on_image, qos_profile_sensor_data)
            self.get_logger().info(f'imagen: {t_img} (sin comprimir)')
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

    def _report(self):
        if self._n_frames == 0 and self._n_stale == 0:
            return
        msg = f'{self._n_frames / 5.0:.1f} cuadros/s procesados'
        if self.yolo is not None and self._n_frames:
            msg += f' | YOLO {self._yolo_ms / self._n_frames:.0f} ms/cuadro'
            votes = self.kpt_vote.votes
            if sum(votes):
                msg += f' | puntos clave: punta=0 {votes[0]} vs punta=1 {votes[1]}'
        if self.deposit_enabled:
            msg += f' | canasto: YOLO {self._n_dep_yolo} / color {self._n_dep_color} cuadros'
        if self._n_stale:
            msg += f' | {self._n_stale} salteados por viejos (> {self.max_age:.2f} s)'
        self.get_logger().info(msg)
        self._n_frames = self._n_stale = 0
        self._n_dep_yolo = self._n_dep_color = 0
        self._yolo_ms = 0.0

    # ---------------- callbacks ----------------
    def on_info(self, msg: CameraInfo):
        K = np.array(msg.k, float).reshape(3, 3)
        if K[0, 0] <= 0:
            return       # camera_info vacío (cámara sin calibrar)
        self.K, self.D = K, np.array(msg.d, float)

    def _projector(self, cam_frame: str, stamp=None) -> Optional[GroundProjector]:
        if self.K is None:
            return None
        try:
            # La cámara gira (servo): la TF del instante de la imagen, no la última. Si
            # todavía no está (o es más vieja que el buffer), la última.
            tf = None
            if stamp is not None and (stamp.sec or stamp.nanosec):
                try:
                    tf = self.tf_buffer.lookup_transform(self.ground_frame, cam_frame,
                                                         Time.from_msg(stamp))
                except tf2_ros.TransformException:
                    tf = None
            if tf is None:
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
                               np.array([t.x, t.y, t.z]), max_range=self.max_range)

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

    def _too_old(self, header) -> bool:
        """Imagen vieja (la PC se atrasó): se saltea para no acumular lag."""
        if self.max_age <= 0.0:
            return False
        age = (self.get_clock().now() - Time.from_msg(header.stamp)).nanoseconds * 1e-9
        if age > self.max_age:
            self._n_stale += 1
            return True
        return False

    def on_compressed(self, msg: CompressedImage):
        if self._too_old(msg.header):
            return
        bgr = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        if bgr is None:
            return                               # JPEG cortado
        self._process(msg.header, bgr)

    def on_image(self, msg: Image):
        if self._too_old(msg.header):
            return
        self._process(msg.header, self.bridge.imgmsg_to_cv2(msg, 'bgr8'))

    def _process(self, header, bgr):
        self._n_frames += 1
        sharp = bgr                              # YOLO se entrenó con imágenes sin desenfocar
        if self.blur_px > 1:
            # el JPEG de la OV2640 tiene bloques 8x8: un blur chico estabiliza el HSV
            bgr = cv2.GaussianBlur(bgr, (self.blur_px | 1, self.blur_px | 1), 0)
        hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
        proj = self._projector(header.frame_id, header.stamp)

        dets = None
        if self.yolo is not None:
            t0 = time.perf_counter()
            dets = self.yolo.detect(sharp)
            self._yolo_ms += 1000.0 * (time.perf_counter() - t0)
            # el canasto en el piso salía como un cubo grande: se corrige antes de usarlos
            # tres cubos juntos de colores distintos = el depósito
            dets = big_cubes_to_baskets(dets, proj, self.dep_zone_min_w,
                                        self.cube_p.border_px, sharp.shape[0])
            dets = cube_groups_to_baskets(dets, min_colors=self.dep_group_colors)
            dets = baskets_from_cubes(dets, hsv, self.colors,
                                      border_px=self.cube_p.border_px)
            arrows_raw = yolo_arrows(dets, hsv, self.colors, self.arrow_p,
                                     self.hybrid_p, self.kpt_vote)
            cubes = yolo_cubes(dets, hsv, self.colors, self.cube_p, proj, self.hybrid_p)
        else:
            arrows_raw = detect_arrows(hsv, self.colors, self.arrow_p)
            cubes = detect_cubes(hsv, self.colors, self.cube_p, proj)
        confirmed = self.tracker.update(arrows_raw)
        # un blob que es flecha no puede ser cubo
        cubes = [c for c in cubes
                 if all(_iou((c.u, c.v, c.w, c.h), (a.u, a.v, a.w, a.h)) < 0.3
                        for a in arrows_raw)]
        deposits = []
        if self.deposit_enabled:
            if dets is not None and ('caja' in self.yolo.names
                                     or any(d.kind == 'basket' for d in dets)):
                # modelo con canastos: YOLO los ubica y el color se mira adentro
                deposits = yolo_deposits(dets, hsv, self.colors, proj)
                if deposits:
                    self._n_dep_yolo += 1
                elif self.dep_strip:
                    # YOLO no lo vio: la tira de colores, por color
                    seen = ([(a.u, a.v, a.w, a.h) for a in arrows_raw]
                            + [(c.u, c.v, c.w, c.h) for c in cubes])
                    deposits = detect_strip_deposits(hsv, self.colors, proj, exclude=seen)
                    if deposits:
                        self._n_dep_color += 1
            else:
                deposits = detect_deposits(hsv, self.colors, self.dep_p, proj)
            if deposits:
                deposits = one_basket(deposits)          # hay un solo canasto
            if self.dep_complete and deposits:
                deposits = complete_strip(deposits, self.colors, proj, self.dep_order,
                                          img_w=bgr.shape[1])
            if deposits:
                deposits = whole_basket(deposits, proj)  # + el canasto entero (color '')

        h, w = bgr.shape[:2]
        self._publish_cubes(header, cubes)
        self._publish_arrows(header, w, h, confirmed, proj)
        self._publish_deposit(header, deposits)
        if self.publish_debug and self.pub_dbg.get_subscription_count() > 0:
            self._publish_debug(header, bgr, cubes, confirmed, arrows_raw, deposits)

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

    def _publish_cubes(self, header, cubes: List[CubeCandidate]):
        arr = CubeDetectionArray()
        arr.header = _hdr(header, self.output_frame)
        arr.cubes = [self._cube_msg(header, c) for c in cubes]
        self.pub_cubes.publish(arr)
        if not cubes:
            self.pub_cube.publish(self._cube_msg(header, None))
        # del más lejano al más cercano: el último mensaje del cuadro es el cubo más
        # cercano (manipulation guarda solo el último para verificar el agarre)
        for c in sorted(cubes, key=_cube_range, reverse=True):
            self.pub_cube.publish(self._cube_msg(header, c))

    def _arrow_position(self, cand, proj):
        """Punto de la flecha en el frame de salida, medido por el tamaño de la punta."""
        shape = cand.shape
        if proj is None:
            return None
        if not getattr(shape, 'head_ok', False):
            return self._arrow_position_box(cand, proj)
        p, keep = self.arrow_p, 1.0 - shape.head_frac
        pg = proj.from_arrow_head(shape.head_apex, shape.head_left, shape.head_right,
                                  width=keep * p.head_width_mm / 1000.0,
                                  length=keep * p.head_len_mm / 1000.0)
        return None if pg is None else self._to_output(pg)

    def _arrow_position_box(self, c, proj):
        """
        Posición de una flecha sin punta medida (lejana, resuelta por YOLO), por su recuadro.

        El lado corto del recuadro es el ancho de la punta (head_width_mm), apunte la
        flecha para donde apunte: horizontal, el alto; vertical, el ancho. Menos
        preciso que la punta, pero alcanza para saber en qué celda está (la
        navegación tolera media celda) y antes estas flechas no tenían posición.
        """
        size = self.arrow_p.head_width_mm / 1000.0
        uc, vc = c.u + c.w / 2.0, c.v + c.h / 2.0
        if c.h <= c.w:
            pg = proj.from_vertical_size(uc, float(c.v), float(c.v + c.h), size)
        else:
            z = proj.K[0, 0] * size / max(1.0, float(c.w))   # profundidad sobre el eje óptico
            ray = np.linalg.solve(proj.K, np.array([uc, vc, 1.0]))
            pg = proj.R_gc @ (ray * z) + proj.t_gc
            if np.hypot(pg[0] - proj.t_gc[0], pg[1] - proj.t_gc[1]) > proj.max_range:
                pg = None
        return None if pg is None else self._to_output(pg)

    def _publish_arrows(self, header, W, H, confirmed, proj=None):
        arr = ArrowDetectionArray()
        arr.header = _hdr(header, self.output_frame)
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
            cut = c.u <= 2 or c.v <= 2 or c.u + c.w >= W - 2 or c.v + c.h >= H - 2
            pos = None if cut else self._arrow_position(c, proj)
            a.position_valid = pos is not None
            if pos is not None:
                a.position.x, a.position.y, a.position.z = (float(v) for v in pos)
            a.confidence = float(ca.confidence)
            arr.arrows.append(a)
        self.pub_arrows.publish(arr)

    def _publish_deposit(self, header, deposits):
        """
        Publica un mensaje por depósito a la vista (cada zona de color del canasto).

        found=false si no hay ninguno. mission_node guarda el último de cada color.
        """
        if not deposits:
            m = DepositDetection()
            m.header = _hdr(header, self.output_frame)
            m.found = False
            self.pub_dep.publish(m)
            return
        for d in deposits:
            m = DepositDetection()
            m.header = _hdr(header, self.output_frame)
            m.found = True
            m.deposit_id, m.color = d.deposit_id, d.color
            m.u, m.v, m.width, m.height = int(d.u), int(d.v), int(d.w), int(d.h)
            m.confidence = float(d.confidence)
            if d.position is not None:
                p = self._to_output(d.position)
                if p is not None:
                    m.position_valid = True
                    m.position.x, m.position.y, m.position.z = (float(v) for v in p)
            self.pub_dep.publish(m)

    def _publish_debug(self, header, bgr, cubes, confirmed, arrows_raw, deposits=()):
        img = bgr.copy()
        for d in deposits:                       # zonas del canasto: recuadro de su color
            col = DRAW.get(d.color, (0, 220, 255))
            if not d.color:                      # canasto entero: fino, por fuera de las zonas
                cv2.rectangle(img, (d.u - 5, d.v - 5), (d.u + d.w + 5, d.v + d.h + 5), col, 1)
                cv2.putText(img, f'CANASTO {d.confidence:.2f}', (d.u, max(14, d.v - 24)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 1)
                continue
            cv2.rectangle(img, (d.u, d.v), (d.u + d.w, d.v + d.h), col, 3)
            txt = f'{d.color} {d.confidence:.2f}'
            cv2.putText(img, txt, (d.u + 2, max(14, d.v - 6)), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        col, 2)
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
        tag = f'YOLO {self.yolo.imgsz}px' if self.yolo is not None else 'HSV'
        cv2.putText(img, tag, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
        out = self.bridge.cv2_to_imgmsg(img, 'bgr8')
        out.header = _hdr(header, header.frame_id)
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
