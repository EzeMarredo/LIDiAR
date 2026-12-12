#!/usr/bin/env python3
"""
Panel de la navegación autónoma del Armadillo (CAID 2026), estilo teleop_gui.

Muestra lo que hace el robot solo: cámara con las detecciones, mapa del laberinto
que arma la navegación (celdas, paredes, flechas, cubos, dónde cree que está),
estado de la misión y de la navegación con el motivo de cada decisión, lo que
manda a los motores (/cmd_vel o, con el control en la ESP, /motion/cmd y lo que la
ESP manda de verdad según /motion/state), ultrasónicos e IMU, y un registro de eventos.

Desde el panel se arranca y se frena la misión, o se le dan órdenes sueltas a la
navegación (explorar, volver, frenar). No publica /cmd_vel: se puede usar con la
navegación corriendo (a diferencia de teleop_gui).

En vivo: velocidad de avance de la navegación (parámetro speed.linear de
navigation_node) y modo del brazo de la misión (arm_mode de mission_node: AUTOMÁTICO
= agarra y suelta solo; MANUAL = el robot espera al operador frente al cubo y en el
inicio). Se cambian con ros2 param set por debajo: se pueden mover en cualquier momento
(el modo del brazo, no con el brazo trabajando).

Brazo (panel BRAZO): mueve los servos (/arm/command, /arm/enable). Con la misión en
arm_mode manual, el robot se queda quieto frente al cubo (y en el inicio con el
cubo) hasta que el operador aprieta LISTO o NO PUDE (/mission/manual_done).

Uso (con caid.launch.xml corriendo, o directamente con monitor:=true):
    ros2 run caid_teleop nav_monitor
    ros2 launch caid_bringup caid.launch.xml monitor:=true

Teclas: ESPACIO o ESC = FRENAR (misión y navegación).
"""

from collections import deque
import io
import json
import math
import threading
import time
import tkinter as tk

from caid_interfaces.msg import (ArrowDetectionArray, CubeDetection, DepositDetection,
                                 MissionState, NavCommand, NavStatus)
from caid_teleop.teleop_gui import (BG, clamp, CYAN, FG, flat_button, Gauge, GREEN, GRID,
                                    ImuStrip, MONO, MUTED, ORANGE, PANEL, panel, PANEL2,
                                    RED, SANS, SonarStrip, TROUGH, YELLOW)
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter, parameter_value_to_python
from rclpy.parameter_client import AsyncParameterClient
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, Imu
from std_msgs.msg import Bool, Empty, Float32, Float32MultiArray, Int32MultiArray, String

try:
    from PIL import Image as PILImage, ImageTk
    HAVE_PIL = True
except ImportError:          # sudo apt install python3-pil python3-pil.imagetk
    HAVE_PIL = False

CAM_W, CAM_H = 640, 480           # tamaño mínimo del video; crece con la ventana
STALE_S = 1.0               # sin mensajes por más que esto: dato viejo (luz roja)
VIDEO_STALE_S = 2.0
LOG_LINES = 400

NAV_NAMES = {0: 'QUIETO', 1: 'EXPLORANDO', 2: 'ACERCÁNDOSE', 3: 'VOLVIENDO', 4: 'YENDO',
             5: 'EN EL INICIO', 6: 'EN EL OBJETIVO', 7: 'CUBO A TIRO', 8: 'PERDIÓ EL CUBO',
             9: 'RECORRIÓ TODO', 10: 'SIN CAMINO', 11: 'VIO EL CUBO'}
WHEELS = ('FL', 'FR', 'RL', 'RR')
M_PER_TICK = math.pi * 0.065 / 20       # rueda de 65 mm, 20 ranuras (= config.h)
# pulsos por ranura [FL, FR, RL, RR] (= ENC_PULSES_PER_SLOT): el trasero izquierdo cuenta
# el doble; así las cuatro distancias se comparan directo
PULSES_PER_SLOT = (1.0, 1.0, 2.0, 1.0)
NAV_COLORS = {0: MUTED, 1: CYAN, 2: YELLOW, 3: CYAN, 4: CYAN, 5: GREEN, 6: GREEN, 7: GREEN,
              8: RED, 9: ORANGE, 10: RED, 11: YELLOW}
MIS_NAMES = {0: 'IDLE', 1: 'EXPLORAR', 2: 'ACERCARSE', 3: 'AGARRAR', 4: 'LLEVAR',
             5: 'DEJAR', 6: 'VOLVER', 7: 'TERMINADA', 255: 'ERROR'}
MIS_COLORS = {0: MUTED, 1: CYAN, 2: YELLOW, 3: ORANGE, 4: CYAN, 5: ORANGE, 6: CYAN,
              7: GREEN, 255: RED}
CUBE_COLORS = {'red': '#ff3b3b', 'green': '#2ee86b', 'blue': '#3b8bff', '': MUTED}
# brazo: [base, hombro, codo, pinza] en grados de servo. Límites = los del firmware
# (arm.c); posturas = poses.home y gripper.* de manipulation_node en caid_params.yaml
# Base: 0 = derecha (entre 65 y 120 puede tapar la ESP32-CAM: ya no se bloquea).
# Hombro 0-180 libre en el panel (pruebas 11/12); el brazo automático usa 90 arriba / 180 abajo.
# Pinza libre 0-180.
# Codo 0-180 en grados de servo, como el resto (el mismo número que "servos:", el yaml
# y el firmware). En el recorrido está en 180.
ARM_JOINTS = (('BASE', 0, 170), ('HOMBRO', 0, 180), ('CODO', 0, 180), ('PINZA', 0, 180))
ARM_OFFSET = (0.0, 0.0, 0.0, 0.0)        # servo = casilla + offset
# manejo del operador frente al cubo (ventana OPERADOR): m/s y rad/s
OP_V, OP_W = 0.15, 1.5
ARM_HOME = [90.0, 90.0, 180.0, 150.0]    # grados de servo
GRIPPER_OPEN, GRIPPER_CLOSED = 150.0, 85.0
# botones SUBIR / BAJAR del hombro
SHOULDER_UP, SHOULDER_DOWN = 90.0, 130.0
# La pinza se mueve de a poco desde el panel (pasos cada GRIPPER_TICK_MS): cerrando de
# golpe empujaba el cubo antes de apretarlo y se le caía (4/12). No depende del firmware.
GRIPPER_SPEED_DEG_S = 25.0
GRIPPER_TICK_MS = 100
HEADING_NAMES = ['adentro (N)', 'derecha (E)', 'afuera (S)', 'izquierda (O)']
ARROW_DIR = {0: 'adelante', 1: 'izquierda', 2: 'derecha', 3: 'atrás', 255: '?'}


class MonitorNode(Node):
    """Suscripciones (todas guardan el último dato) y las órdenes del panel."""

    def __init__(self):
        super().__init__('nav_monitor')
        qos = qos_profile_sensor_data
        self.lock = threading.Lock()
        self.us_hist = deque(maxlen=300)
        self.imu_hist = deque(maxlen=400)
        self.t = {}                       # tópico -> último instante recibido
        self.nav = None                   # NavStatus
        self.mis = None                   # MissionState
        self.map = None                   # dict del JSON de /navigation/map
        self.cmd = (0.0, 0.0)
        self.motion = (0, 0.0)            # /motion/cmd: (modo, v)
        self.motion_w = 0.0               # /motion/state: giro que manda la ESP
        self.enc = None                   # /motion/state [9, 12]: velocidad medida, ruedas
        # /wheel_ticks: pulsos de cada rueda [FL, FR, RL, RR] (para medir rueda por rueda)
        self.ticks_hist = deque(maxlen=20)            # (t, [pulsos])
        self.ticks_zero = None                        # pulsos al apretar "en 0"
        self.cube = None                  # (t, CubeDetection)
        self.deposit = {}                 # color -> (t, DepositDetection): zonas del canasto
        self.arrows = (0.0, [])
        self.img = {'debug': None, 'raw': None}    # fuente -> (t, n, datos)
        self.frames = {'debug': 0, 'raw': 0}

        self.create_subscription(Float32MultiArray, '/ultrasonic', self._on_us, qos)
        self.create_subscription(Imu, '/imu', self._on_imu, qos)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.create_subscription(Float32MultiArray, '/motion/cmd', self._on_motion, 10)
        self.create_subscription(Float32MultiArray, '/motion/state', self._on_motion_state, qos)
        self.create_subscription(Int32MultiArray, '/wheel_ticks', self._on_ticks, qos)
        self.create_subscription(NavStatus, '/navigation/status', self._on_nav, 10)
        self.create_subscription(String, '/navigation/map', self._on_map, 10)
        self.create_subscription(MissionState, '/mission/state', self._on_mis, 10)
        self.create_subscription(CubeDetection, '/perception/cube', self._on_cube, 10)
        self.create_subscription(ArrowDetectionArray, '/perception/arrows', self._on_arrows, 10)
        self.create_subscription(DepositDetection, '/perception/deposit', self._on_deposit, 10)
        # RELIABLE: la imagen sin comprimir (~900 KB) en best effort se pierde entera
        # si se pierde un fragmento (llegaba a 0.9 fps con la percepción a ~7)
        self.create_subscription(Image, '/perception/debug_image', self._on_debug,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(CompressedImage, '/camera/image_raw/compressed',
                                 self._on_raw, qos)

        self.pub_nav = self.create_publisher(NavCommand, '/navigation/command', 10)
        self.pub_start = self.create_publisher(Empty, '/mission/start', 10)
        self.pub_stop = self.create_publisher(Empty, '/mission/stop', 10)
        self.pub_arm = self.create_publisher(Float32MultiArray, '/arm/command', 10)
        self.pub_arm_en = self.create_publisher(Bool, '/arm/enable', 10)
        self.pub_manual = self.create_publisher(Bool, '/mission/manual_done', 10)
        # manejo del operador (navigation_node lo reenvía a la ESP sin freno frontal)
        self.pub_op = self.create_publisher(Twist, '/operator/cmd_vel', 10)
        # parámetros en vivo de otros nodos
        self.params = {'nav': AsyncParameterClient(self, 'navigation_node'),
                       'mis': AsyncParameterClient(self, 'mission_node'),
                       'cam': AsyncParameterClient(self, 'camera_node')}
        self.param_val = {}               # ('nav', 'speed.linear') -> valor conocido
        self.param_events = deque()       # textos para el registro del panel
        self.create_timer(2.0, self._poll_params)
        self.arm_state = None
        self.create_subscription(Float32MultiArray, '/arm/state', self._on_arm_state, qos)
        self.pub_pan = self.create_publisher(Float32, '/camera/pan/command', 10)
        self.pan = None
        self.create_subscription(Float32, '/camera/pan/state', self._on_pan, 10)

    # ------------------------------------------------ callbacks
    def _mark(self, key):
        self.t[key] = time.time()

    def _on_us(self, msg):
        with self.lock:
            self.us_hist.append((time.time(), list(msg.data[:3])))
            self._mark('us')

    def _on_imu(self, msg):
        q = msg.orientation
        a = msg.linear_acceleration
        with self.lock:
            self.imu_hist.append((time.time(), 2.0 * math.atan2(q.z, q.w),
                                  msg.angular_velocity.z,
                                  math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z)))
            self._mark('imu')

    def _on_cmd(self, msg):
        with self.lock:
            self.cmd = (msg.linear.x, msg.angular.z)
            self._mark('cmd')

    def _on_motion(self, msg):
        d = msg.data
        if len(d) < 2 or int(round(d[1])) == 9:      # 9: paquete de ganancias
            return
        with self.lock:
            mode = int(round(d[1]))
            v = float(d[2]) if mode in (1, 2) and len(d) > 2 else 0.0
            self.motion = (mode, v)
            if mode == 1 and len(d) > 3:
                self.motion_w = float(d[3])
            self._mark('motion')

    def _on_motion_state(self, msg):
        if len(msg.data) >= 7:
            with self.lock:
                if self.motion[0] != 1:
                    self.motion_w = float(msg.data[6])
                if len(msg.data) >= 13:
                    self.enc = (float(msg.data[9]), int(msg.data[12]), float(msg.data[8]))
                self._mark('mstate')

    def _on_ticks(self, msg):
        if len(msg.data) >= 4:
            with self.lock:
                d = [int(x) for x in msg.data[:4]]
                self.ticks_hist.append((time.time(), d))
                if self.ticks_zero is None:
                    self.ticks_zero = list(d)
                self._mark('ticks')

    def zero_ticks(self):
        with self.lock:
            if self.ticks_hist:
                self.ticks_zero = list(self.ticks_hist[-1][1])

    def wheels(self):
        """Por rueda [FL, FR, RL, RR]: (distancia desde el 0 [m], velocidad [m/s])."""
        with self.lock:
            if not self.ticks_hist or self.ticks_zero is None:
                return None
            t1, d1 = self.ticks_hist[-1]
            t0, d0 = next(((t, d) for t, d in self.ticks_hist if t1 - t <= 0.6),
                          self.ticks_hist[-1])
            z = self.ticks_zero
        dt = t1 - t0
        k = [M_PER_TICK / p for p in PULSES_PER_SLOT]
        return [((d1[i] - z[i]) * k[i],
                 (d1[i] - d0[i]) * k[i] / dt if dt > 0.05 else 0.0) for i in range(4)]

    def _on_pan(self, msg):
        with self.lock:
            self.pan = float(msg.data)
            self._mark('pan')

    def _on_arm_state(self, msg):
        if len(msg.data) >= 4:
            with self.lock:
                self.arm_state = [float(x) for x in msg.data[:4]]
                self._mark('arm')

    def _on_nav(self, msg):
        with self.lock:
            self.nav = msg
            self._mark('nav')

    def _on_map(self, msg):
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        with self.lock:
            self.map = data
            self._mark('map')

    def _on_mis(self, msg):
        with self.lock:
            self.mis = msg
            self._mark('mis')

    def _on_cube(self, msg):
        if msg.found:
            with self.lock:
                self.cube = (time.time(), msg)

    def _on_deposit(self, msg):
        if msg.found:
            with self.lock:
                self.deposit[msg.color or '?'] = (time.time(), msg)

    def _on_arrows(self, msg):
        with self.lock:
            self.arrows = (time.time(), list(msg.arrows))

    def _on_debug(self, msg):
        with self.lock:
            self.frames['debug'] += 1
            self.img['debug'] = (time.time(), self.frames['debug'], msg)

    def _on_raw(self, msg):
        with self.lock:
            self.frames['raw'] += 1
            self.img['raw'] = (time.time(), self.frames['raw'], bytes(msg.data))

    # ------------------------------------------------ lectura desde la GUI
    def snapshot(self):
        with self.lock:
            return {'t': dict(self.t), 'nav': self.nav, 'mis': self.mis, 'map': self.map,
                    'cmd': self.cmd, 'motion': self.motion, 'motion_w': self.motion_w,
                    'enc': self.enc,
                    'cube': self.cube, 'deposit': dict(self.deposit), 'arrows': self.arrows,
                    'arm': self.arm_state,
                    'pan': self.pan, 'params': dict(self.param_val),
                    'us': list(self.us_hist), 'imu': list(self.imu_hist)}

    def image(self, source):
        with self.lock:
            return self.img[source]

    def age(self, key, now=None):
        t = self.t.get(key)
        return None if t is None else (now or time.time()) - t

    # ------------------------------------------------ órdenes
    def nav_command(self, mode, color='', reset_map=False):
        m = NavCommand()
        m.mode = mode
        m.target_color = color
        m.reset_map = reset_map
        self.pub_nav.publish(m)

    def mission_start(self):
        self.pub_start.publish(Empty())

    def mission_stop(self):
        self.pub_stop.publish(Empty())

    def send_arm(self, angles):
        self.pub_arm.publish(Float32MultiArray(data=[float(a) for a in angles]))

    def arm_enable(self, on):
        self.pub_arm_en.publish(Bool(data=bool(on)))

    def send_pan(self, deg):
        self.pub_pan.publish(Float32(data=float(deg)))

    # ---------- parámetros en vivo ----------
    def _poll_params(self):
        for key, names in (('nav', ['speed.linear']), ('mis', ['arm_mode']),
                           ('cam', ['pan.center_deg', 'pan.sign', 'image.rotate180'])):
            cli = self.params[key]
            if not cli.services_are_ready():
                continue
            fut = cli.get_parameters(names)
            fut.add_done_callback(lambda f, k=key, n=names: self._got_params(k, n, f))

    def _got_params(self, key, names, fut):
        try:
            values = fut.result().values
        except Exception:  # noqa: B902
            return
        with self.lock:
            for n, v in zip(names, values):
                self.param_val[(key, n)] = parameter_value_to_python(v)

    def set_param(self, key, name, value):
        cli = self.params[key]
        if not cli.services_are_ready():
            self.param_events.append((f'{name}: el nodo no responde (¿está corriendo?)', 'err'))
            return
        fut = cli.set_parameters([Parameter(name, value=value)])

        def done(f):
            try:
                r = f.result().results[0]
            except Exception as e:  # noqa: B902
                self.param_events.append((f'{name}: error ({e})', 'err'))
                return
            if r.successful:
                with self.lock:
                    self.param_val[(key, name)] = value
                self.param_events.append((f'{name} = {value}', 'ok'))
            else:
                self.param_events.append((f'{name} no se cambió: {r.reason}', 'warn'))
        fut.add_done_callback(done)

    def manual_done(self, ok):
        self.pub_manual.publish(Bool(data=bool(ok)))

    def operator_drive(self, v, w):
        tw = Twist()
        tw.linear.x, tw.angular.z = float(v), float(w)
        self.pub_op.publish(tw)


def image_to_pil(msg):
    """sensor_msgs/Image (bgr8, rgb8 o mono8) -> PIL.Image."""
    h, w = msg.height, msg.width
    buf = np.frombuffer(bytes(msg.data), np.uint8)
    if msg.encoding in ('bgr8', 'rgb8'):
        arr = buf.reshape(h, msg.step)[:, :w * 3].reshape(h, w, 3)
        if msg.encoding == 'bgr8':
            arr = arr[:, :, ::-1]
        return PILImage.fromarray(np.ascontiguousarray(arr), 'RGB')
    if msg.encoding == 'mono8':
        return PILImage.fromarray(buf.reshape(h, msg.step)[:, :w].copy(), 'L')
    raise ValueError(f'codificación {msg.encoding} no soportada')


class MazeView:
    """Mapa que arma la navegación: celdas, paredes, flechas, cubos y el robot."""

    def __init__(self, parent):
        self.c = tk.Canvas(parent, bg=BG, highlightthickness=0, width=520, height=520)

    def draw(self, m):
        c = self.c
        c.delete('all')
        W, H = max(c.winfo_width(), 100), max(c.winfo_height(), 100)
        if not m:
            c.create_text(W / 2, H / 2, text='SIN MAPA\n\n(¿corre navigation_node?)',
                          fill=MUTED, font=(SANS, 14, 'bold'), justify='center')
            return
        cells = [tuple(v) for v in m['visited']] + [tuple(m['cell'])]
        for a, b in m['edges'] + m['blocked']:
            cells += [tuple(a), tuple(b)]
        cells += [tuple(v) for v in m['cubes'].values()]
        xs, ys = [x for x, _ in cells], [y for _, y in cells]
        x0, x1 = min(xs + [-1]) - 0.6, max(xs + [1]) + 0.6
        y0, y1 = min(ys + [0]) - 0.6, max(ys + [2]) + 0.6
        px = min((W - 20) / (x1 - x0), (H - 20) / (y1 - y0), 90.0)
        ox = (W - (x1 - x0) * px) / 2 - x0 * px
        oy = (H - (y1 - y0) * px) / 2 + y1 * px

        def sx(x):
            return ox + x * px

        def sy(y):
            return oy - y * px

        visited = {tuple(v) for v in m['visited']}
        edges = {(tuple(a), tuple(b)) for a, b in m['edges']}
        blocked = {(tuple(a), tuple(b)) for a, b in m['blocked']}

        def ed(a, b):
            return (a, b) if a <= b else (b, a)

        # grilla de fondo
        for gx in range(int(math.floor(x0)), int(math.ceil(x1)) + 1):
            for gy in range(int(math.floor(y0)), int(math.ceil(y1)) + 1):
                c.create_rectangle(sx(gx - 0.5), sy(gy + 0.5), sx(gx + 0.5), sy(gy - 0.5),
                                   outline=GRID, fill=BG)
        for cell in visited:
            fill = '#1d2a33' if cell != (0, 0) else '#2a2533'
            c.create_rectangle(sx(cell[0] - 0.5), sy(cell[1] + 0.5),
                               sx(cell[0] + 0.5), sy(cell[1] - 0.5), outline='', fill=fill)
        c.create_text(sx(0), sy(0), text='INICIO', fill=MUTED, font=(SANS, 8, 'bold'))

        # paredes: lado de una celda visitada sin paso abierto conocido
        sides = (((0, 1), (-0.5, 0.5, 0.5, 0.5)), ((1, 0), (0.5, 0.5, 0.5, -0.5)),
                 ((0, -1), (-0.5, -0.5, 0.5, -0.5)), ((-1, 0), (-0.5, 0.5, -0.5, -0.5)))
        for cell in visited:
            if cell == (0, 0):
                continue
            for (dx, dy), (ax, ay, bx, by) in sides:
                n = (cell[0] + dx, cell[1] + dy)
                e = ed(cell, n)
                seg = (sx(cell[0] + ax), sy(cell[1] + ay), sx(cell[0] + bx), sy(cell[1] + by))
                if e in blocked:
                    c.create_line(*seg, fill=RED, width=4, dash=(6, 3))
                elif e not in edges:
                    c.create_line(*seg, fill=FG, width=3)
        for a, b in edges:                  # pasos abiertos: punteado tenue
            c.create_line(sx(a[0]), sy(a[1]), sx(b[0]), sy(b[1]), fill=TROUGH, dash=(2, 4))

        # flechas vistas: triángulo del color en la celda, apuntando al rumbo
        for (cell, color, d) in m['arrows']:
            hx, hy = ((0, 1), (1, 0), (0, -1), (-1, 0))[d % 4]
            cx, cy = sx(cell[0]), sy(cell[1])
            r = px * 0.28
            tip = (cx + hx * r, cy - hy * r)
            base = [(cx - hx * r * 0.4 + hy * r * 0.5, cy + hy * r * 0.4 + hx * r * 0.5),
                    (cx - hx * r * 0.4 - hy * r * 0.5, cy + hy * r * 0.4 - hx * r * 0.5)]
            c.create_polygon(*tip, *base[0], *base[1], fill=CUBE_COLORS.get(color, MUTED),
                             outline='')
        # cubos vistos
        for color, cell in m['cubes'].items():
            r = px * 0.16
            cx, cy = sx(cell[0]) + px * 0.22, sy(cell[1]) - px * 0.22
            c.create_rectangle(cx - r, cy - r, cx + r, cy + r,
                               fill=CUBE_COLORS.get(color, MUTED), outline=FG)

        # robot: donde cree la navegación que está (pose continua)
        x, y, yaw = m['pose']
        cs = m.get('cell_size', 1.0) or 1.0
        rx, ry = sx(x / cs), sy(y / cs)
        r = px * 0.3
        pts = []
        for da, rr in ((0.0, r), (2.5, r * 0.8), (-2.5, r * 0.8)):
            pts += [rx + rr * math.cos(yaw + da), ry - rr * math.sin(yaw + da)]
        c.create_polygon(*pts, fill=YELLOW, outline=BG, width=2)

        c.create_text(8, 8, anchor='nw', fill=MUTED, font=(MONO, 9),
                      text=f'celda {tuple(m["cell"])}  ·  {len(visited) - 1} visitadas  ·  '
                           f'pasada {m.get("pass", 1)}  ·  fase {m.get("phase", "?")}')
        c.create_text(8, H - 8, anchor='sw', fill=MUTED, font=(SANS, 8),
                      text='▲ robot   ■ cubo visto   ▶ flecha   ── pared   '
                           '- - paso trabado (rojo)')


class App:

    def __init__(self, root, node):
        self.root, self.node = root, node
        self.t0 = time.time()
        self._photo = None
        self._drawn = None
        self._fps = {'debug': [0, time.time(), 0.0], 'raw': [0, time.time(), 0.0]}
        self.yaw_offset = 0.0
        self._last = {'nav': None, 'mis': None}

        root.title('ARMADILLO // AUTÓNOMO')
        root.configure(bg=BG)
        root.geometry('2100x1150')
        root.minsize(1700, 900)

        self._build_header()
        self._build_footer()
        body = tk.Frame(root, bg=BG)
        body.pack(fill='both', expand=True, padx=10, pady=(0, 6))
        body.rowconfigure(0, weight=1)
        body.columnconfigure(0, weight=3, minsize=CAM_W + 24)
        body.columnconfigure(1, weight=2, minsize=420)
        body.columnconfigure(2, weight=0)
        self._build_camera(body).grid(row=0, column=0, sticky='nsew', padx=(0, 8))
        self._build_map(body).grid(row=0, column=1, sticky='nsew')
        self._build_right(body).grid(row=0, column=2, sticky='nsew', padx=(8, 0))

        for key in ('<space>', '<Escape>'):
            root.bind(key, lambda _e: self.stop_all())
        self.log('Panel listo. ESPACIO o ESC frena todo.')
        self.refresh()

    # ---------------------------------------------------- cabecera / pie
    def _build_header(self):
        h = tk.Frame(self.root, bg=BG, pady=8)
        h.pack(side='top', fill='x', padx=10)
        tk.Frame(h, bg=CYAN, width=8, height=34).pack(side='left', padx=(0, 10))
        tk.Label(h, text='ARMADILLO', bg=BG, fg=FG,
                 font=(SANS, 22, 'bold italic')).pack(side='left')
        tk.Label(h, text='  LIDiAR · CAID 2026 · NAVEGACIÓN AUTÓNOMA', bg=BG, fg=MUTED,
                 font=(SANS, 10, 'italic')).pack(side='left', pady=(8, 0))
        tk.Button(h, text='■  FRENAR', command=self.stop_all, relief='flat', bd=0,
                  bg=RED, fg='white', activebackground='#8e0000', activeforeground='white',
                  font=(SANS, 13, 'bold italic'), padx=18, pady=6,
                  cursor='hand2').pack(side='right')
        self.lights = {}
        for name in ('MISIÓN', 'NAV', 'VIDEO', 'IMU', 'ESP32'):
            box = tk.Frame(h, bg=BG, padx=10)
            box.pack(side='right')
            cv = tk.Canvas(box, width=14, height=14, bg=BG, highlightthickness=0)
            cv.pack(side='left', padx=(0, 5))
            dot = cv.create_oval(2, 2, 12, 12, fill=TROUGH, outline='')
            tk.Label(box, text=name, bg=BG, fg=MUTED, font=(SANS, 9, 'bold')).pack(side='left')
            self.lights[name] = (cv, dot)
        self.timer_label = tk.Label(h, text='00:00', bg=BG, fg=YELLOW, font=(MONO, 13, 'bold'))
        self.timer_label.pack(side='right', padx=20)

    def _light(self, name, color):
        cv, dot = self.lights[name]
        cv.itemconfig(dot, fill=color)

    def _build_footer(self):
        f = tk.Frame(self.root, bg=PANEL, padx=10, pady=6)
        f.pack(side='bottom', fill='x', padx=10, pady=(0, 8))
        tk.Label(f, text='EVENTOS', bg=PANEL, fg=MUTED, font=(SANS, 8, 'bold')).pack(anchor='w')
        self.log_text = tk.Text(f, height=5, bg=BG, fg=FG, font=(MONO, 9), relief='flat',
                                bd=0, highlightthickness=0, wrap='none')
        self.log_text.pack(fill='x')
        for tag, color in (('warn', ORANGE), ('err', RED), ('ok', GREEN), ('mis', CYAN)):
            self.log_text.tag_configure(tag, foreground=color)
        self.log_text.config(state='disabled')

    def log(self, text, tag=None):
        t = time.time() - self.t0
        self.log_text.config(state='normal')
        self.log_text.insert('end', f'{int(t // 60):02d}:{t % 60:04.1f}  {text}\n', tag)
        lines = int(self.log_text.index('end-1c').split('.')[0])
        if lines > LOG_LINES:
            self.log_text.delete('1.0', f'{lines - LOG_LINES}.0')
        self.log_text.see('end')
        self.log_text.config(state='disabled')

    # ---------------------------------------------------- cámara
    def _build_camera(self, parent):
        p = panel(parent, 'CÁMARA', YELLOW)
        bar = tk.Frame(p, bg=PANEL)
        bar.pack(fill='x', pady=(0, 6))
        self.cam_src = tk.StringVar(value='debug')
        for val, txt in (('debug', 'CON DETECCIONES'), ('raw', 'CRUDA')):
            tk.Radiobutton(bar, text=txt, value=val, variable=self.cam_src, bg=PANEL, fg=FG,
                           selectcolor=PANEL2, activebackground=PANEL, activeforeground=CYAN,
                           font=(SANS, 9, 'bold'), highlightthickness=0).pack(side='left')
        # detecciones abajo; el video ocupa todo el resto (la caja no se agranda
        # con su contenido, así el texto "SIN SEÑAL" no deforma la columna)
        self.det_text = tk.Label(p, bg=PANEL, fg=FG, font=(MONO, 10), justify='left',
                                 anchor='nw')
        self.det_text.pack(side='bottom', fill='x')
        tk.Label(p, text='DETECCIONES', bg=PANEL, fg=MUTED,
                 font=(SANS, 8, 'bold')).pack(side='bottom', anchor='w')
        self.cam_info = tk.Label(p, bg=PANEL, fg=MUTED, font=(MONO, 9), anchor='w')
        self.cam_info.pack(side='bottom', fill='x', pady=(4, 8))
        box = tk.Frame(p, bg=BG, width=CAM_W, height=CAM_H)
        box.pack(fill='both', expand=True)
        box.pack_propagate(False)
        self.cam_box = box
        self.cam_label = tk.Label(box, bg=BG, fg=MUTED, text='SIN SEÑAL',
                                  font=(SANS, 14, 'bold'))
        self.cam_label.pack(fill='both', expand=True)
        return p

    def update_video(self):
        src = self.cam_src.get()
        data = self.node.image(src)
        now = time.time()
        st = self._fps[src]
        frames = data[1] if data else 0
        if now - st[1] >= 1.0:
            st[2] = (frames - st[0]) / (now - st[1])
            st[0], st[1] = frames, now
        live = data is not None and now - data[0] <= VIDEO_STALE_S
        self._light('VIDEO', GREEN if live else RED)
        if not live:
            self._photo = None
            hint = ('¿corre perception_node?' if src == 'debug' else '¿corre camera_node?')
            self.cam_label.config(image='', text=f'SIN SEÑAL\n\n{hint}', fg=RED)
            return
        bw, bh = max(self.cam_box.winfo_width(), 160), max(self.cam_box.winfo_height(), 120)
        if (src, frames, bw, bh) == self._drawn or not HAVE_PIL:
            return
        try:
            img = (image_to_pil(data[2]) if src == 'debug'
                   else PILImage.open(io.BytesIO(data[2])))
            img.load()
        except Exception:  # noqa: B902
            return
        scale = min(bw / img.width, bh / img.height)
        img = img.resize((max(1, int(img.width * scale)), max(1, int(img.height * scale))))
        self._photo = ImageTk.PhotoImage(img)
        self.cam_label.config(image=self._photo, text='')
        self._drawn = (src, frames, bw, bh)
        self.cam_info.config(text=f'{"/perception/debug_image" if src == "debug" else "JPEG"}'
                                  f' · {st[2]:4.1f} fps')

    def update_detections(self, snap):
        now = time.time()
        lines = []
        cube = snap['cube']
        if cube and now - cube[0] <= 1.0:
            m = cube[1]
            pos = (f'x {m.position.x:+.2f} y {m.position.y:+.2f} m' if m.position_valid
                   else 'sin posición')
            lines.append(f'CUBO   {m.color:<6s} {pos}  conf {m.confidence:.2f}')
        else:
            lines.append('CUBO   —')
        t_ar, arrows = snap['arrows']
        if arrows and now - t_ar <= 1.0:
            for a in arrows[:4]:
                pos = (f'x {a.position.x:+.2f} y {a.position.y:+.2f}' if a.position_valid
                       else 'sin pos.')
                lines.append(f'FLECHA {a.color:<6s} {ARROW_DIR.get(a.direction, "?"):<10s}'
                             f'{pos}  conf {a.confidence:.2f}')
        else:
            lines.append('FLECHA —')
        deps = [m for t, m in (snap.get('deposit') or {}).values() if now - t <= 1.0]
        for m in sorted(deps, key=lambda m: m.u):          # de izquierda a derecha
            pos = (f'x {m.position.x:+.2f} y {m.position.y:+.2f} m' if m.position_valid
                   else 'sin posición')
            lines.append(f'CANASTO {m.color or "?":<6s}{pos}  conf {m.confidence:.2f}')
        if not deps:
            lines.append('CANASTO —')
        self.det_text.config(text='\n'.join(lines))

    # ---------------------------------------------------- mapa y navegación
    def _build_map(self, parent):
        p = panel(parent, 'MAPA (lo que cree la navegación)', CYAN)
        self.maze = MazeView(p)
        self.maze.c.pack(fill='both', expand=True)

        nav = tk.Frame(p, bg=PANEL)
        nav.pack(fill='x', pady=(8, 0))
        self.nav_state = tk.Label(nav, text='—', bg=PANEL, fg=MUTED,
                                  font=(SANS, 15, 'bold italic'), anchor='w')
        self.nav_state.grid(row=0, column=0, sticky='w')
        self.nav_detail = tk.Label(nav, text='', bg=PANEL, fg=FG, font=(MONO, 10),
                                   anchor='w', justify='left', wraplength=330)
        self.nav_detail.grid(row=1, column=0, sticky='w')
        self.nav_info = tk.Label(nav, text='', bg=PANEL, fg=MUTED, font=(MONO, 9), anchor='w',
                                 justify='left', wraplength=330)
        self.nav_info.grid(row=2, column=0, sticky='w')
        gauges = tk.Frame(nav, bg=PANEL)
        gauges.grid(row=0, column=1, rowspan=3, sticky='e')
        nav.columnconfigure(0, weight=1)
        self.g_v = Gauge(gauges, 'AVANCE', 'm/s', 0.3, signed=True, size=120)
        self.g_v.c.pack(side='left')
        self.g_w = Gauge(gauges, 'GIRO', 'rad/s', 3.0, signed=True, size=120)
        self.g_w.c.pack(side='left')
        return p

    # ---------------------------------------------------- misión, órdenes, sensores
    def _build_right(self, parent):
        col = tk.Frame(parent, bg=BG)
        p = panel(col, 'MISIÓN', ORANGE)
        p.pack(fill='x')
        self.mis_state = tk.Label(p, text='—', bg=PANEL, fg=MUTED,
                                  font=(SANS, 20, 'bold italic'), anchor='w')
        self.mis_state.pack(fill='x')
        self.mis_target = tk.Label(p, text='', bg=PANEL, fg=FG, font=(SANS, 11, 'bold'),
                                   anchor='w')
        self.mis_target.pack(fill='x')
        self.mis_detail = tk.Label(p, text='', bg=PANEL, fg=FG, font=(MONO, 10), anchor='w',
                                   justify='left', wraplength=400)
        self.mis_detail.pack(fill='x', pady=(2, 8))
        row = tk.Frame(p, bg=PANEL)
        row.pack(fill='x')
        flat_button(row, '▶  START MISIÓN', self.mission_start, color=GREEN,
                    fg=BG).pack(side='left', expand=True, fill='x', padx=(0, 4))
        flat_button(row, '■  STOP MISIÓN', self.mission_stop, color=RED,
                    fg='white').pack(side='left', expand=True, fill='x')
        rm = tk.Frame(p, bg=PANEL)
        rm.pack(fill='x', pady=(6, 0))
        tk.Label(rm, text='BRAZO', bg=PANEL, fg=MUTED, font=(SANS, 9, 'bold')).pack(side='left')
        self.arm_mode_btn = {}
        for mode, text in (('auto', 'AUTOMÁTICO'), ('manual', 'MANUAL (operador)')):
            b = flat_button(rm, text, lambda m=mode: self.set_arm_mode(m))
            b.pack(side='left', expand=True, fill='x', padx=(4, 0))
            self.arm_mode_btn[mode] = b

        q = panel(col, 'NAVEGACIÓN SUELTA (sin misión)', CYAN)
        q.pack(fill='x', pady=(8, 0))
        r1 = tk.Frame(q, bg=PANEL)
        r1.pack(fill='x')
        tk.Label(r1, text='color', bg=PANEL, fg=MUTED, font=(SANS, 9, 'bold')).pack(side='left')
        self.nav_color = tk.StringVar(value='red')
        for c in ('red', 'green', 'blue', ''):
            tk.Radiobutton(r1, text=c or 'ninguno', value=c, variable=self.nav_color, bg=PANEL,
                           fg=CUBE_COLORS[c], selectcolor=PANEL2, activebackground=PANEL,
                           font=(SANS, 9, 'bold'), highlightthickness=0).pack(side='left')
        self.reset_map = tk.BooleanVar(value=True)
        rv = tk.Frame(q, bg=PANEL)
        rv.pack(side='bottom', fill='x', pady=(6, 0))
        tk.Label(rv, text='VELOCIDAD m/s', bg=PANEL, fg=MUTED,
                 font=(SANS, 9, 'bold')).pack(side='left')
        self.v_var = tk.DoubleVar(value=0.40)
        sc = tk.Scale(rv, from_=0.05, to=0.40, orient='horizontal', variable=self.v_var,
                      resolution=0.01, showvalue=True, bg=PANEL, fg=FG, troughcolor=TROUGH,
                      highlightthickness=0, bd=0, font=(MONO, 8),
                      command=lambda _v: self._speed_changed())
        sc.pack(side='left', fill='x', expand=True)
        self.v_now = tk.Label(rv, text='nav: —', bg=PANEL, fg=MUTED, font=(MONO, 9))
        self.v_now.pack(side='left', padx=(6, 0))
        self._v_job = None
        self._v_touched = 0.0
        tk.Checkbutton(r1, text='borrar mapa', variable=self.reset_map, bg=PANEL, fg=FG,
                       selectcolor=PANEL2, activebackground=PANEL, font=(SANS, 9),
                       highlightthickness=0).pack(side='right')
        r2 = tk.Frame(q, bg=PANEL)
        r2.pack(fill='x', pady=(6, 0))
        flat_button(r2, 'EXPLORAR', self.nav_explore).pack(side='left', expand=True, fill='x')
        flat_button(r2, 'VOLVER AL INICIO', self.nav_return).pack(
            side='left', expand=True, fill='x', padx=4)
        flat_button(r2, 'QUIETO', self.nav_hold, color=ORANGE, fg=BG).pack(
            side='left', expand=True, fill='x')

        self._build_arm(col)

        s = panel(col, 'SENSORES', GREEN)
        s.pack(fill='both', expand=True, pady=(8, 0))
        self.sonar = SonarStrip(s)
        self.sonar.frame.pack(fill='x')
        self.imu_strip = ImuStrip(s, self.zero_yaw)
        self.imu_strip.frame.pack(fill='x', pady=(10, 0))
        er = tk.Frame(s, bg=PANEL)
        er.pack(fill='x', pady=(8, 0))
        self.enc_info = tk.Label(er, text='ENCODERS: sin datos', bg=PANEL, fg=MUTED,
                                 font=(MONO, 10, 'bold'), justify='left', anchor='w')
        self.enc_info.pack(side='left', fill='x', expand=True)
        flat_button(er, 'EN 0', self.node.zero_ticks).pack(side='right', anchor='n')
        self.link_info = tk.Label(s, text='', bg=PANEL, fg=MUTED, font=(MONO, 9),
                                  justify='left', anchor='w', wraplength=420)
        self.link_info.pack(fill='x', pady=(4, 0))
        return col

    # ---------------------------------------------------- acciones
    def stop_all(self):
        self.node.mission_stop()
        self.node.nav_command(NavCommand.HOLD)
        self.log('■ FRENAR: misión detenida y navegación quieta', 'err')

    def mission_start(self):
        self.node.mission_start()
        self.log('▶ START misión', 'mis')

    def mission_stop(self):
        self.node.mission_stop()
        self.log('■ STOP misión', 'warn')

    # ---------------------------------------------------- brazo
    def _build_arm(self, col):
        a = panel(col, 'BRAZO Y CÁMARA', YELLOW)
        a.pack(fill='x', pady=(8, 0))
        self.arm_wait = tk.Label(a, text='', bg=PANEL, fg=ORANGE, font=(SANS, 11, 'bold'),
                                 anchor='w')
        self.arm_wait.pack(fill='x')
        # Ángulos escritos a mano (no sliders: arrastrar manda decenas de posiciones
        # intermedias). Se mandan recién con MOVER o Enter, y solo si son válidos.
        self.arm_vars, self.arm_boxes = [], []
        # al abrir, las casillas quedan en HOME (90 / 90 / 90 / 150): lo que informa la ESP
        # al arrancar no es donde está el brazo (los servos están sueltos)
        self._arm_synced = True
        self._arm_sync_mis = None       # estado de la misión del último sincronizado
        self._grip_sent = None          # último ángulo de pinza mandado desde el panel
        self._arm_job = None            # reenvío o rampa de la pinza pendiente
        grid = tk.Frame(a, bg=PANEL)
        grid.pack(fill='x')
        for i, (name, lo, hi) in enumerate(ARM_JOINTS):
            tk.Label(grid, text=name, anchor='w', bg=PANEL, fg=MUTED,
                     font=(SANS, 9, 'bold')).grid(row=i, column=0, sticky='w')
            v = tk.StringVar(value=f'{ARM_HOME[i] - ARM_OFFSET[i]:.0f}')
            box = tk.Spinbox(grid, from_=lo, to=hi, increment=1, textvariable=v, width=6,
                             font=(MONO, 11), justify='right', bg=PANEL2, fg=FG,
                             insertbackground=FG, buttonbackground=PANEL2, relief='flat')
            box.grid(row=i, column=1, padx=4, pady=1)
            box.bind('<Return>', lambda _e: self._arm_move())
            hint = f'{lo}-{hi}°'
            tk.Label(grid, text=hint, anchor='w', bg=PANEL, fg=MUTED,
                     font=(MONO, 8)).grid(row=i, column=2, sticky='w')
            self.arm_vars.append(v)
            self.arm_boxes.append(box)
        flat_button(grid, '▶ MOVER\nBRAZO', self._arm_move, color=YELLOW, fg=BG).grid(
            row=0, column=3, rowspan=4, sticky='nsew', padx=(6, 0))
        grid.columnconfigure(2, weight=1)
        r = tk.Frame(a, bg=PANEL)
        r.pack(fill='x', pady=(4, 0))
        tk.Label(r, text='CÁMARA', anchor='w', bg=PANEL, fg=MUTED,
                 font=(SANS, 9, 'bold')).pack(side='left')
        # como antes: grados respecto del servo en 90 (+ izquierda); 50 = al frente
        self.pan_var = tk.StringVar(value='50')
        self.pan_box = tk.Spinbox(r, from_=-90, to=90, increment=5, textvariable=self.pan_var,
                                  width=6, font=(MONO, 11), justify='right', bg=PANEL2, fg=FG,
                                  insertbackground=FG, buttonbackground=PANEL2, relief='flat')
        self.pan_box.pack(side='left', padx=4)
        self.pan_box.bind('<Return>', lambda _e: self._pan_send())
        tk.Label(r, text='-90..90° (50 = al frente)', bg=PANEL, fg=MUTED,
                 font=(MONO, 8)).pack(side='left')
        flat_button(r, 'GIRAR', self._pan_send).pack(side='right')
        r = tk.Frame(a, bg=PANEL)
        r.pack(fill='x', pady=(2, 0))
        self.rot_btn = flat_button(r, '⟲ GIRAR IMAGEN 180°', self._rotate_image)
        self.rot_btn.pack(side='left', fill='x', expand=True)
        tk.Label(r, text='si la cámara se ve al revés', bg=PANEL, fg=MUTED,
                 font=(MONO, 8)).pack(side='left', padx=(6, 0))
        self.arm_now = tk.Label(a, text='servos: —', bg=PANEL, fg=MUTED, font=(MONO, 9),
                                anchor='w')
        self.arm_now.pack(fill='x', pady=(2, 4))
        r1 = tk.Frame(a, bg=PANEL)
        r1.pack(fill='x')
        for text, cmd in (('ACTIVAR', lambda: self._arm_on(True)),
                          ('SOLTAR', lambda: self._arm_on(False)),
                          ('HOME', self._arm_home),
                          ('ABRIR', lambda: self._gripper(GRIPPER_OPEN)),
                          ('CERRAR', lambda: self._gripper(GRIPPER_CLOSED))):
            flat_button(r1, text, cmd).pack(side='left', expand=True, fill='x', padx=1)
        r3 = tk.Frame(a, bg=PANEL)
        r3.pack(fill='x', pady=(2, 0))
        for text, deg in ((f'▲ SUBIR (hombro {SHOULDER_UP:.0f})', SHOULDER_UP),
                          (f'▼ BAJAR (hombro {SHOULDER_DOWN:.0f})', SHOULDER_DOWN)):
            flat_button(r3, text, lambda d=deg: self._shoulder(d)).pack(
                side='left', expand=True, fill='x', padx=1)
        r2 = tk.Frame(a, bg=PANEL)
        r2.pack(fill='x', pady=(6, 0))
        flat_button(r2, '✓  LISTO', lambda: self._manual(True), color=GREEN, fg=BG).pack(
            side='left', expand=True, fill='x', padx=(0, 4))
        flat_button(r2, '✗  NO PUDE', lambda: self._manual(False), color=RED,
                    fg='white').pack(side='left', expand=True, fill='x')

    def _speed_changed(self):
        # se manda cuando el slider deja de moverse (vale también para la misión)
        self._v_touched = time.time()
        if self._v_job is not None:
            self.root.after_cancel(self._v_job)
        self._v_job = self.root.after(300, self._speed_send)

    def _speed_send(self):
        self._v_job = None
        self.node.set_param('nav', 'speed.linear', round(float(self.v_var.get()), 2))

    def set_arm_mode(self, mode):
        self.node.set_param('mis', 'arm_mode', mode)
        self.log(f'→ misión: brazo {"AUTOMÁTICO" if mode == "auto" else "MANUAL"}')

    def _cam_center(self):
        par = self.node.snapshot()['params']
        c = par.get(('cam', 'pan.center_deg'))
        sg = par.get(('cam', 'pan.sign'))
        return (140.0 if c is None else float(c)), (1.0 if sg is None else float(sg))

    def _pan_send(self):
        try:
            deg = float(self.pan_var.get().replace(',', '.'))
        except ValueError:
            self.pan_box.config(bg='#5a1a1a')
            self.log(f'cámara: "{self.pan_var.get()}" no es un número', 'err')
            return
        if not -90.0 <= deg <= 90.0:
            self.pan_box.config(bg='#5a1a1a')
            self.log(f'cámara: {deg:.0f}° fuera de -90..90', 'err')
            return
        self.pan_box.config(bg=PANEL2)
        center, sign = self._cam_center()
        # la casilla es respecto del servo en 90; camera_node, respecto del frente
        self.node.send_pan((90.0 + deg - center) * sign)
        self.log(f'cámara → {deg:+.0f}°')

    def _rotate_image(self):
        cur = self.node.snapshot()['params'].get(('cam', 'image.rotate180'))
        new = not bool(cur)
        self.node.set_param('cam', 'image.rotate180', new)
        self.log(f'→ cámara: imagen {"girada 180°" if new else "normal"}')

    def _arm_angles(self):
        """Ángulos escritos, validados; None (y la casilla en rojo) si alguno no sirve."""
        out, bad = [], []
        for i, ((name, lo, hi), v, box) in enumerate(zip(ARM_JOINTS, self.arm_vars,
                                                         self.arm_boxes)):
            try:
                deg = float(v.get().replace(',', '.'))
            except ValueError:
                deg = None
            why = None
            if deg is None:
                why = f'"{v.get()}" no es un número'
            elif not lo <= deg <= hi:
                why = f'{deg:.0f}° fuera de {lo}-{hi}'
            box.config(bg='#5a1a1a' if why else PANEL2)
            if why:
                bad.append(f'{name.lower()}: {why}')
            out.append(None if deg is None else deg + ARM_OFFSET[i])
        if bad:
            self.log('brazo: no se mueve — ' + '; '.join(bad), 'err')
            return None
        return out

    def _arm_move(self):
        angles = self._arm_angles()
        if angles is not None:
            self._arm_send(angles)
            self.log('brazo → ' + ' / '.join(f'{a:.0f}' for a in angles)
                     + '  (base / hombro / codo / pinza)')

    def _arm_send(self, angles, again=True):
        if self._arm_job is not None:           # un comando nuevo pisa la rampa anterior
            self.root.after_cancel(self._arm_job)
            self._arm_job = None
        angles = list(angles)
        g0, g1 = self._grip_sent, angles[3]
        step = GRIPPER_SPEED_DEG_S * GRIPPER_TICK_MS / 1000.0
        if g0 is not None and abs(g1 - g0) > step:
            self._grip_ramp(angles, g0, step)
            return
        # dos veces: best effort hasta la ESP32
        self.node.send_arm(angles)
        self._grip_sent = g1
        if again:
            self._arm_job = self.root.after(300, lambda: self._arm_send(angles, False))

    def _grip_ramp(self, angles, g, step):
        """Lleva la pinza de a 'step' grados hacia angles[3]; el resto va directo."""
        self._arm_job = None
        g += max(-step, min(step, angles[3] - g))
        self.node.send_arm(angles[:3] + [g])
        self._grip_sent = g
        if abs(angles[3] - g) < 1e-6:
            self._arm_job = self.root.after(300, lambda: self._arm_send(angles, False))
        else:
            self._arm_job = self.root.after(GRIPPER_TICK_MS,
                                            lambda: self._grip_ramp(angles, g, step))

    def _arm_on(self, on):
        if on:
            angles = self._arm_angles()      # cualquier comando activa los servos
            if angles is None:
                return
            self._arm_send(angles)
        else:
            self.node.arm_enable(False)
        self.log(f'brazo: servos {"activos" if on else "sueltos"}')

    def _arm_home(self):
        for v, a, o in zip(self.arm_vars, ARM_HOME, ARM_OFFSET):
            v.set(f'{a - o:.0f}')
        self._arm_move()

    def _gripper(self, deg):
        self.arm_vars[3].set(f'{deg:.0f}')
        self._arm_move()

    def _shoulder(self, deg):
        """Solo el hombro; el resto queda como está en las casillas."""
        self.arm_vars[1].set(f'{deg:.0f}')
        self._arm_move()

    def _manual(self, ok):
        self.node.manual_done(ok)
        self.log(f'→ misión: operador {"LISTO" if ok else "NO PUDE"}', 'ok' if ok else 'warn')
        self._close_popup()

    # Ventana que salta (con pitido) cuando la misión queda esperando al operador:
    # GRASP = el robot está frente al cubo (ultrasónico frontal en approach.us_target),
    # DEPOSIT = volvió al inicio con el cubo. Se cierra sola al seguir la misión.
    def _operator_popup(self, detail, state):
        if detail is None:
            self._close_popup()
            return
        if getattr(self, '_popup', None) is not None:
            return
        grasp = state == 3
        self.root.bell()
        w = tk.Toplevel(self.root, bg=BG, padx=24, pady=18)
        w.title('OPERADOR')
        w.attributes('-topmost', True)
        w.protocol('WM_DELETE_WINDOW', lambda: None)   # se cierra con LISTO / NO PUDE
        tk.Label(w, text='AGARRÁ EL CUBO' if grasp else 'DEJÁ EL CUBO EN EL CANASTO',
                 bg=BG, fg=YELLOW, font=(SANS, 22, 'bold')).pack(pady=(0, 8))
        tk.Label(w, text=detail, bg=BG, fg=FG, font=(SANS, 12), wraplength=520,
                 justify='center').pack(pady=(0, 6))
        tk.Label(w, text=('Brazo: BRAZO Y CÁMARA del panel (ABRIR / CERRAR / MOVER BRAZO).\n'
                          'LISTO = cubo agarrado: vuelve al inicio, a los canastos.'
                          if grasp else
                          'Movelo con BRAZO Y CÁMARA del panel.\n'
                          'LISTO = cubo dejado: sigue con el próximo color.'),
                 bg=BG, fg=MUTED, font=(SANS, 11), justify='center').pack(pady=(0, 14))
        self._drive_pad(w)
        row = tk.Frame(w, bg=BG)
        row.pack(fill='x')
        flat_button(row, '✓  LISTO', lambda: self._manual(True), color=GREEN, fg=BG).pack(
            side='left', fill='x', expand=True, padx=(0, 6), ipady=8)
        if grasp:
            flat_button(row, '✗  NO PUDE', lambda: self._manual(False), color=RED,
                        fg=FG).pack(side='left', fill='x', expand=True, ipady=8)
        self._popup = w
        self.log(('▶ OPERADOR: agarrá el cubo y apretá LISTO' if grasp else
                  '▶ OPERADOR: dejá el cubo en el canasto y apretá LISTO'), 'warn')

    # Manejo libre (sin freno frontal) mientras la misión espera: mantener apretado un
    # botón o una flecha del teclado. Se manda cada 100 ms; al soltar, frena.
    def _drive_pad(self, w):
        self._op_vw = (0.0, 0.0)
        tk.Label(w, text='MANEJAR (mantener apretado, o flechas / WASD del teclado)',
                 bg=BG, fg=CYAN, font=(SANS, 10, 'bold')).pack(pady=(0, 4))
        pad = tk.Frame(w, bg=BG)
        pad.pack(pady=(0, 14))
        moves = {'up': (OP_V, 0.0), 'down': (-OP_V, 0.0),
                 'left': (0.0, OP_W), 'right': (0.0, -OP_W)}
        for key, text, r, c in (('up', '▲', 0, 1), ('left', '◀', 1, 0),
                                ('down', '▼', 1, 1), ('right', '▶', 1, 2)):
            b = flat_button(pad, text, color=PANEL2, width=4)
            b.config(font=(SANS, 16, 'bold'))
            b.grid(row=r, column=c, padx=3, pady=3, ipady=4)
            b.bind('<ButtonPress-1>', lambda e, vw=moves[key]: self._op_set(vw))
            b.bind('<ButtonRelease-1>', lambda e: self._op_set((0.0, 0.0)))
        keys = {'Up': 'up', 'w': 'up', 'Down': 'down', 's': 'down',
                'Left': 'left', 'a': 'left', 'Right': 'right', 'd': 'right'}
        for k, m in keys.items():
            w.bind(f'<KeyPress-{k}>', lambda e, vw=moves[m]: self._op_set(vw))
            w.bind(f'<KeyRelease-{k}>', lambda e: self._op_set((0.0, 0.0)))
        w.focus_force()
        self._op_loop()

    def _op_set(self, vw):
        stop = vw == (0.0, 0.0) and getattr(self, '_op_vw', (0.0, 0.0)) != (0.0, 0.0)
        self._op_vw = vw
        if stop:
            self.node.operator_drive(0.0, 0.0)

    def _op_loop(self):
        if getattr(self, '_popup', None) is None and getattr(self, '_op_job', None):
            return
        vw = getattr(self, '_op_vw', (0.0, 0.0))
        if vw != (0.0, 0.0):
            self.node.operator_drive(*vw)
        self._op_job = self.root.after(100, self._op_loop)

    def _close_popup(self):
        self._op_vw = (0.0, 0.0)
        job = getattr(self, '_op_job', None)
        if job is not None:
            self.root.after_cancel(job)
            self._op_job = None
        w = getattr(self, '_popup', None)
        self._popup = None
        if w is not None:
            try:
                w.destroy()
            except tk.TclError:
                pass

    def nav_explore(self):
        color, reset = self.nav_color.get(), self.reset_map.get()
        self.node.nav_command(NavCommand.EXPLORE, color, reset)
        self.log(f'→ navegación: EXPLORAR color "{color}"'
                 f'{" (mapa nuevo: el robot tiene que estar en el inicio)" if reset else ""}')

    def nav_return(self):
        self.node.nav_command(NavCommand.RETURN)
        self.log('→ navegación: VOLVER AL INICIO')

    def nav_hold(self):
        self.node.nav_command(NavCommand.HOLD)
        self.log('→ navegación: QUIETO', 'warn')

    def zero_yaw(self):
        hist = self.node.snapshot()['imu']
        if hist:
            self.yaw_offset = hist[-1][1]

    # ---------------------------------------------------- refresco
    def refresh(self):
        now = time.time()
        snap = self.node.snapshot()
        el = now - self.t0
        self.timer_label.config(text=f'{int(el // 60):02d}:{int(el % 60):02d}')

        def fresh(key, lim=STALE_S):
            t = snap['t'].get(key)
            return t is not None and now - t <= lim

        self._light('ESP32', GREEN if fresh('us') else RED)
        self._light('IMU', GREEN if fresh('imu') else RED)
        self._light('NAV', GREEN if fresh('nav') else RED)
        self._light('MISIÓN', GREEN if fresh('mis', 2.0) else TROUGH)

        self.update_video()
        self.update_detections(snap)
        self.maze.draw(snap['map'] if fresh('map', 3.0) else None)

        nav = snap['nav']
        if nav is not None:
            name = NAV_NAMES.get(nav.state, str(nav.state))
            self.nav_state.config(text=name, fg=NAV_COLORS.get(nav.state, FG)
                                  if fresh('nav') else MUTED)
            self.nav_detail.config(text=nav.detail)
            self.nav_info.config(
                text=f'celda ({nav.cell_x}, {nav.cell_y}) · '
                     f'mira {HEADING_NAMES[nav.heading % 4]}\n'
                     f'busca "{nav.target_color or "—"}" · {nav.cells_visited} celdas')
            key = (nav.state, nav.detail)
            if key != self._last['nav']:
                self._last['nav'] = key
                tag = ('err' if nav.state in (8, 10) else 'warn'
                       if ('trabado' in nav.detail or 'sin datos' in nav.detail
                           or nav.state == 9) else None)
                self.log(f'NAV  {name}: {nav.detail}', tag)
        mis = snap['mis']
        if mis is not None:
            name = MIS_NAMES.get(mis.state, str(mis.state))
            self.mis_state.config(text=name, fg=MIS_COLORS.get(mis.state, FG))
            col = mis.target_color
            self.mis_target.config(text=f'objetivo: {col or "sin fijar (sigue la 1ª flecha)"}',
                                   fg=CUBE_COLORS.get(col, FG))
            self.mis_detail.config(text=mis.detail)
            key = (mis.state, mis.detail)
            if key != self._last['mis']:
                self._last['mis'] = key
                self.log(f'MISIÓN  {name}: {mis.detail}',
                         'err' if mis.state == 255 else 'ok' if mis.state == 7 else 'mis')

        arm = snap['arm'] if fresh('arm') else None
        while self.node.param_events:
            text, tag = self.node.param_events.popleft()
            self.log(f'parámetro: {text}', tag)
        par = snap['params']
        v = par.get(('nav', 'speed.linear'))
        self.v_now.config(text='nav: —' if v is None else f'nav: {v:.2f}')
        if v is not None and now - self._v_touched > 3.0 and abs(self.v_var.get() - v) > 1e-3:
            self.v_var.set(v)                          # lo cambió otro: el slider lo sigue
        rot = par.get(('cam', 'image.rotate180'))
        self.rot_btn.config(bg=ORANGE if rot else PANEL2, fg=BG if rot else FG,
                            text='⟲ IMAGEN GIRADA 180° (volver)' if rot else '⟲ GIRAR IMAGEN 180°')
        mode = par.get(('mis', 'arm_mode'))
        for m, b in self.arm_mode_btn.items():
            on = m == mode
            b.config(bg=(GREEN if m == 'auto' else ORANGE) if on else PANEL2,
                     fg=BG if on else FG)
        pan = snap['pan'] if fresh('pan') else None
        txt = 'servos: ' + ('—' if arm is None else '  '.join(f'{a:.0f}°' for a in arm))
        center, sign = self._cam_center()
        txt += '   cámara: ' + ('—' if pan is None else f'{center + pan * sign - 90.0:+.0f}°')
        self.arm_now.config(text=txt)
        mis_state = snap['mis'].state if snap['mis'] is not None else None
        if mis_state != self._arm_sync_mis:
            # la misión movió el brazo (postura del recorrido): las casillas se ponen
            # donde está de verdad, así un botón no lo hace saltar a un valor viejo.
            # El primer estado (al abrir el panel) no cuenta: quedan en HOME.
            if self._arm_sync_mis is not None:
                self._arm_synced = False
            self._arm_sync_mis = mis_state
        if arm is not None:
            if self._arm_job is None and len(arm) > 3:
                self._grip_sent = float(arm[3])      # la rampa arranca de donde está
            # mientras la misión maneja el brazo (explorar, acercarse, llevar, volver:
            # postura del recorrido) las casillas lo siguen todo el tiempo; si no, se
            # quedaban con lo que había al cambiar de estado, antes de que se moviera
            if mis_state in (1, 2, 4, 6):
                self._arm_synced = False
            if not self._arm_synced and self._arm_job is None:   # casillas = el brazo real
                self._arm_synced = True
                for v, a, o in zip(self.arm_vars, arm, ARM_OFFSET):
                    v.set(f'{a - o:.0f}')
        mis = snap['mis']
        waiting = mis is not None and mis.state in (3, 5) and 'MANUAL' in mis.detail
        self.arm_wait.config(text='▶ LA MISIÓN ESPERA AL OPERADOR: mover el brazo y apretar '
                                  'LISTO' if waiting else '')
        self._operator_popup(mis.detail if waiting else None, mis.state if waiting else None)

        v, w = snap['cmd'] if fresh('cmd') else (0.0, 0.0)
        if fresh('motion') and snap['t'].get('motion', 0.0) >= snap['t'].get('cmd', 0.0):
            v, w = snap['motion'][1], snap['motion_w']      # control en la ESP
        self.g_v.set(v)
        self.g_w.set(w)
        self.sonar.update(snap['us'])
        self.imu_strip.update(snap['imu'], self.yaw_offset)

        ages = []
        cmd_key = ('motion', 'motion') if fresh('motion') else ('cmd', 'cmd_vel')
        for key, name in (('us', 'US'), ('imu', 'IMU'), cmd_key,
                          ('nav', 'nav'), ('map', 'mapa'), ('mis', 'misión')):
            t = snap['t'].get(key)
            ages.append(f'{name} ' + ('—' if t is None else f'{clamp(now - t, 0, 99):.1f}s'))
        enc = snap['enc'] if fresh('mstate') else None
        wh = self.node.wheels() if fresh('ticks') else None
        lines = []
        if enc is not None:
            used = ' '.join(n for i, n in enumerate(WHEELS) if enc[1] & (1 << i)) or 'NINGUNA'
            lines.append(f'ENCODERS  avance {enc[0]:+.2f} m/s  usa: {used}')
        if wh is not None:
            lines.append('      ' + ''.join(f'{n:>7}' for n in WHEELS))
            lines.append('dist m' + ''.join(f'{d:7.2f}' for d, _ in wh))
            lines.append('vel m/s' + ''.join(f'{v:7.2f}' for _, v in wh)[1:])
        if not lines:
            self.enc_info.config(text='ENCODERS: sin datos de la ESP', fg=MUTED)
        else:
            self.enc_info.config(text='\n'.join(lines),
                                 fg=GREEN if enc is not None and enc[1] else ORANGE)
        self.link_info.config(text='último dato hace:  ' + '  ·  '.join(ages))
        self.root.after(100, self.refresh)


def main(args=None):
    rclpy.init(args=args)
    node = MonitorNode()
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
    root = tk.Tk()
    App(root, node)
    try:
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
