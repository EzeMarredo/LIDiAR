"""
Navegación autónoma por el laberinto del Armadillo (CAID 2026).

Mapa: grilla de celdas de `maze.cell_length` construida durante la prueba
(celdas visitadas, pasos abiertos entre celdas y flechas vistas de cada color).
Celda (0, 0) = zona de inicio, afuera del laberinto. Rumbo 0 = hacia adentro (+y).

Modos (NavCommand):
  EXPLORE   buscar el cubo de un color. En cada celda: ir a donde ya se vio ese
            cubo (BFS) > flecha de ese color > celda vecina sin visitar > ir a
            la frontera más cercana (BFS).
            Se detiene sola al ver el cubo buscado (TARGET_FOUND).
  APPROACH  acercarse al cubo detectado hasta la distancia de agarre
  RETURN    volver a la zona de inicio por el camino más corto conocido (BFS)
  GOTO      ir a una celda conocida (BFS)
  HOLD      quieto

Publica la pose estimada como TF map -> base_footprint (para ver en RViz qué cree
navigation sobre dónde está el robot).

Sensores (sin encoders):
  /ultrasonic  [frente, izq, der] en m. Paredes, centrado lateral y distancia
               recorrida cuando hay una pared adelante (odometría 'fused').
  /imu         sensor_msgs/Imu del MPU6050 (firmware esp32_main): rumbo en
               orientation (envuelto en ±180°: acá se desenvuelve) y giro en
               angular_velocity.z. Giros de 90° medidos de verdad (no por pulsos
               de rueda, que en un skid-steer patinan) y rumbo para mantener al
               robot paralelo al pasillo.

Control en el pasillo (con IMU): realimentación de los dos estados del robot.
  ω = k_heading · (θ_ref + corr − θ_imu),   corr = clamp(k_lateral · e, ±max_correction)
El IMU mide el rumbo θ y los ultrasónicos el desvío lateral e = (izq − der)/2:
el término de rumbo amortigua y el lateral lleva al centro, sin derivar señales
ruidosas. Con paredes a la vista, la corrección promedio también corrige θ_ref
(la deriva del giróscopo): ver _steer().
Flechas: la cámara ve hasta ~0.9 m, o sea 2 celdas adelante, así que una flecha
vista no es necesariamente de la celda donde está el robot. Si percepción manda
la posición de la flecha (position_valid), se ubica en la grilla: la flecha está
sobre una pared, y las paredes están en las rectas k + 1/2 (en unidades de
celda); la celda dueña es la del lado de esa pared donde está el robot. Así
funciona igual con flechas en la pared de enfrente o en una lateral. Cada
detección es un voto por un rumbo; vale el más votado (con al menos
arrows.min_votes), así una lectura equivocada suelta no pisa a las buenas. Sin
posición, la flecha queda pendiente y se asigna a la próxima bifurcación (modo
viejo, que se equivoca si hay otra bifurcación antes).
"""

from collections import deque
from enum import Enum
import json
import math

from caid_interfaces.msg import (ArrowDetection, ArrowDetectionArray, CubeDetection,
                                 NavCommand, NavStatus)
from geometry_msgs.msg import TransformStamped, Twist
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray, Int32MultiArray, String
from tf2_ros import TransformBroadcaster

DXY = ((0, 1), (1, 0), (0, -1), (-1, 0))          # rumbo 0..3 -> paso en la grilla
START = (0, 0)
FIRST_CELL = (0, 1)
REL = {'straight': 0, 'right': 1, 'left': -1}
REL_NAME = {0: 'recto', 1: 'derecha', -1: 'izquierda', 2: 'media vuelta'}
ARROW_REL = {ArrowDetection.FORWARD: 0, ArrowDetection.LEFT: -1,
             ArrowDetection.RIGHT: 1, ArrowDetection.BACK: 2}


def edge(a, b):
    return (a, b) if a <= b else (b, a)


def step(cell, heading):
    dx, dy = DXY[heading % 4]
    return (cell[0] + dx, cell[1] + dy)


def arrow_cell(cell_xy, heading, offset, cell, x, y):
    """
    Celda dueña de una flecha vista en (x, y) de base_link (m).

    El robot está en cell_xy, corrido 'offset' m en su rumbo. En unidades de
    celda, los centros están en enteros y las paredes en k + 1/2. La flecha
    está pegada a una pared: la coordenada más cercana a un k + 1/2 dice qué
    pared (vertical u horizontal), y la celda dueña es la de ese lado de la
    pared donde está el robot (desde el otro lado no se ve). La otra coordenada
    se redondea. Tolera errores de distancia de hasta media celda.
    """
    hx, hy = DXY[heading % 4]
    lx, ly = DXY[(heading + 3) % 4]             # izquierda del robot
    rx = cell_xy[0] + offset / cell * hx
    ry = cell_xy[1] + offset / cell * hy
    px = rx + (x * hx + y * lx) / cell
    py = ry + (x * hy + y * ly) / cell
    if abs(px % 1.0 - 0.5) <= abs(py % 1.0 - 0.5):     # pared vertical (x = k + 1/2)
        w = math.floor(px) + 0.5
        return (int(math.floor(px) if rx < w else math.ceil(px)), int(round(py)))
    w = math.floor(py) + 0.5
    return (int(round(px)), int(math.floor(py) if ry < w else math.ceil(py)))


def heading_to_yaw(h):
    return math.pi / 2.0 - h * math.pi / 2.0      # rumbo 0 = +y, 1 = +x


class Phase(Enum):
    HOLD = 0        # quieto, publicando ceros
    MOVE = 1        # avanzando una celda
    SETTLE = 2      # quieto en el centro de la celda, esperando lecturas frescas
    TURN = 3        # girando en el lugar
    APPROACH = 4    # acercándose al cubo
    BACKUP = 5      # volviendo marcha atrás al centro de la celda


class NavigationNode(Node):

    def __init__(self):
        super().__init__('navigation_node')

        # ---------- parámetros ----------
        self.rate = float(self._p('rate_hz', 20.0))
        self.odom_mode = str(self._p('odometry', 'fused'))            # fused | time | ticks

        self.cell = float(self._p('maze.cell_length', 0.32))
        self.side_wall = float(self._p('maze.side_wall_max', 0.20))
        self.front_wall = float(self._p('maze.front_wall_max', 0.22))
        # más lejos que esto en 2 de los 3 ultrasónicos = afuera del laberinto
        self.outside_dist = float(self._p('maze.outside_dist', 1.6))
        self.front_stop = float(self._p('maze.front_stop', 0.07))
        # Lecturas falsas del frontal (crosstalk entre los HC-SR04 que comparten TRIG,
        # eco del piso, el brazo adelante): una caída brusca en un pasillo libre no
        # puede ser real (el robot avanza ~2 cm entre lecturas). El frontal recién
        # vale para frenar o corregir el avance después de front_confirm lecturas
        # seguidas que no saltan más de front_jump m entre sí.
        self.front_jump = float(self._p('maze.front_jump', 0.10))
        self.front_confirm = int(self._p('maze.front_confirm', 2))
        self.side_target = float(self._p('maze.side_target', 0.06))
        self.learn_side = bool(self._p('maze.learn_side_target', True))

        wheel_d = float(self._p('robot.wheel_diameter', 0.065))
        ppr = int(self._p('robot.encoder_ppr', 20))
        self.m_per_tick = math.pi * wheel_d / ppr

        # odometría 'fused': tiempo x velocidad, corregida con la pared de enfrente
        self.front_odom_max = float(self._p('odom.front_max', 0.70))
        self.us_latency = float(self._p('odom.us_latency', 0.10))
        self.odom_gain = float(self._p('odom.front_gain', 0.5))
        self.front_max_yaw = math.radians(float(self._p('odom.front_max_yaw_deg', 4.0)))
        # el robot sigue avanzando ~v·move_stop_lead después de mandar 0 (inercia)
        self.move_stop_lead = float(self._p('odom.stop_lead', 0.10))
        self.speed_scale = float(self._p('odom.speed_scale', 1.0))
        self.adapt_scale = bool(self._p('odom.adapt_speed_scale', True))
        # Modelo de los motores del firmware: cualquier velocidad pedida > 0 arranca
        # en MOTOR_MIN_DUTY (min_frac del PWM) y llega al 100 % en motor_max_speed.
        # Velocidad real ~ max_speed * PWM: con min_frac 0.6, pedir 0.05 o 0.15 da
        # casi lo mismo. 0 = proporcional (firmware sin potencia mínima).
        self.motor_min_frac = float(self._p('odom.motor_min_frac', 0.0))
        self.motor_max_speed = float(self._p('odom.motor_max_speed', 0.29))
        self.edge_margin = float(self._p('odom.side_edge_margin', 0.02))

        self.v_cruise = float(self._p('speed.linear', 0.15))
        self.w_turn = float(self._p('speed.turn', 1.2))
        self.v_backup = float(self._p('speed.backup', 0.08))

        self.kp = float(self._p('centering.kp', 4.0))                 # sin IMU (PD)
        self.kd = float(self._p('centering.kd', 0.3))
        self.dead = float(self._p('centering.dead_zone', 0.01))
        self.w_max = float(self._p('centering.max_angular', 1.0))
        self.k_head = float(self._p('centering.k_heading', 4.0))         # con IMU
        self.k_lat = float(self._p('centering.k_lateral', 6.0))
        self.max_corr = math.radians(float(self._p('centering.max_correction_deg', 12.0)))
        self.align_rate = float(self._p('centering.align_rate', 0.15))
        self.align_max_e = float(self._p('centering.align_max_error', 0.03))

        self.turn_mode = str(self._p('turn.mode', 'imu'))              # imu | time | ticks
        self.turn_tol = math.radians(float(self._p('turn.tolerance_deg', 2.0)))
        self.turn_kp = float(self._p('turn.kp', 3.0))
        self.w_turn_min = float(self._p('turn.min_speed', 0.6))
        self.stop_lead = float(self._p('turn.stop_lead', 0.08))
        self.ticks_90 = int(self._p('turn.ticks_90', 6))
        self.time_90 = float(self._p('turn.time_90', 1.3))

        self.imu_timeout = float(self._p('imu.timeout', 0.3))
        self.imu_latency = float(self._p('imu.latency', 0.04))

        self.settle_time = float(self._p('decision.settle_time', 0.6))
        self.pass_through = bool(self._p('decision.pass_through', True))
        self.link_timeout = float(self._p('link.timeout', 0.5))      # s sin datos -> pausa
        # trabado: manda avanzar y no avanza (chocó en ángulo, una rueda trabada)
        self.stall_time = float(self._p('stall.time', 1.5))          # s sin avanzar
        self.stall_dist = float(self._p('stall.distance', 0.03))     # m que se acerca el frontal
        self.stall_ticks = float(self._p('stall.ticks', 3.0))        # o pulsos de encoder
        self.stall_backup = float(self._p('stall.backup', 0.08))     # m que retrocede
        # pegado a un costado (lateral < side_close): el retroceso hace un arco que
        # corre el centro del robot hacia el medio del pasillo
        self.side_close = float(self._p('stall.side_close', 0.10))
        self.nudge_turn = float(self._p('stall.nudge_turn', 0.6))     # rad/s del arco
        # EXPLORED_ALL recién después de recorrer todo esta cantidad de veces
        self.explore_passes = int(self._p('decision.explore_passes', 2))
        self.link_imu_wait = float(self._p('link.imu_wait', 5.0))    # s esperando solo al IMU
        self.us_fresh = float(self._p('decision.us_fresh', 0.5))   # s de antigüedad máxima
        # reactive: en cada cruce decide con lo que ve (cubo > flecha > regla de la
        # mano), sin depender del mapa. map: exploración por mapa de celdas (anterior).
        self.reactive = str(self._p('decision.strategy', 'map')) == 'reactive'
        self.hand = str(self._p('decision.hand', 'right'))            # right | left
        # sin flecha: true = sigue derecho mientras pueda y dobla (hacia 'hand') solo
        # con pared adelante; false = regla de la mano (dobla en cada abertura de ese lado)
        self.straight_first = bool(self._p('decision.straight_first', False))
        self.preference = [REL[s] for s in
                           self._p('decision.preference', ['straight', 'right', 'left'])]

        self.arrow_timeout = float(self._p('arrows.timeout', 4.0))
        # flechas con posición más lejos que esto no se ubican en el mapa: la
        # distancia por tamaño del recuadro es muy imprecisa y caían en cualquier celda
        self.arrow_max_dist = float(self._p('arrows.max_dist', 1.5))
        # frente a la pared, con una flecha vista pero sin sentido resuelto todavía:
        # espera hasta esto (s) antes de decidir por la regla de la mano
        self.arrow_wait = float(self._p('arrows.wait', 1.5))
        # |y| máximo (m) de una flecha para considerarla adelante (en la pared del fondo)
        self.arrow_ahead_y = float(self._p('arrows.ahead_y', 0.35))
        self.arrow_min_conf = float(self._p('arrows.min_confidence', 0.6))
        self.arrow_min_votes = int(self._p('arrows.min_votes', 2))
        self.arrow_turn_guard = float(self._p('arrows.turn_guard', 0.15))   # s tras un giro

        self.grasp_x = float(self._p('approach.grasp_distance', 0.15))
        self.app_tol = float(self._p('approach.tolerance', 0.01))
        # pasarse hasta esto de la distancia de agarre también vale (no retrocede)
        self.app_over = float(self._p('approach.overshoot_max', 0.05))
        # TARGET_FOUND solo con el cubo adelante, en el mismo pasillo
        self.target_max_x = float(self._p('approach.target_max_x', 0.9))
        self.target_max_y = float(self._p('approach.target_max_y', 0.15))
        self.app_kp = float(self._p('approach.kp', 1.0))
        self.app_vmax = float(self._p('approach.max_speed', 0.06))
        self.app_fresh = float(self._p('approach.fresh', 0.5))
        self.app_lost = float(self._p('approach.lost_timeout', 2.0))
        self.cube_min_conf = float(self._p('approach.min_confidence', 0.5))

        self.publish_tf = bool(self._p('tf.publish', True))
        self.map_frame = str(self._p('tf.map_frame', 'map'))
        self.base_frame = str(self._p('tf.base_frame', 'base_footprint'))

        # ---------- estado ----------
        self.front = self.left = self.right = None      # metros, None = sin lectura
        self._front_raw_prev = None                     # lectura frontal anterior
        self._front_steady = 0                          # lecturas seguidas sin saltos
        self._us_t = None                               # última lectura ultrasónica
        self._waiting_us = False
        self._link_paused = False                       # pausa por falta de datos
        self._prog_t = None                             # último avance real (trabado)
        self._prog_front = None
        self._prog_offset = 0.0
        self._prog_ticks = 0.0
        self._explore_pass = 1
        self._reanchors = 0                             # veces que se perdió
        self.hand_now = self.hand                       # mano en uso (cambia en una isla)
        self.loop_seen = set()                          # (celda, rumbo) decididos sin flecha
        self.react_arrows = {}                          # color -> (t, rumbo absoluto)
        self._last_opened = []
        self._inside_start = False
        self._avoid_next = set()                        # rel a evitar en la próxima decisión
        self._unknown_arrow_t = -1e9                    # última flecha sin sentido resuelto
        self._us_hist = deque(maxlen=5)                 # últimas lecturas (para decidir)
        self._turn_prog_t = 0.0                         # último avance real del giro (IMU)
        self._nudge = False                             # retroceso para destrabarse
        self._nudge_try = 0                             # 0: para atrás, 1: para adelante
        self._pause_detail = ''
        self.w_center = 0.0
        self._prev_e = None
        self._prev_t = 0.0
        self.ticks = None                               # (izq, der) pulsos acumulados
        self._last_ticks = None
        self.yaw = self.yaw_rate = 0.0                  # último dato del IMU
        self.imu_status = 0
        self._yaw_raw = None                            # última muestra envuelta (±π)
        self.imu_t = None
        self._imu_warned = False
        self._front_prev = None
        self._side_prev = [None, None]              # izq, der: ¿había pared? (bordes)
        self.cubes = {}                                 # color -> (t, x, y) en base_link

        self.mode = NavCommand.HOLD
        self.target = ''
        self.goal = START
        self.status = NavStatus.HOLDING
        self.detail = 'esperando comando'
        self._reset_map()

        self.phase = Phase.HOLD
        self._phase_t0 = self._now()
        self._last_loop_t = self._now()
        self._turn_rel = 0
        self._turn_end_t = -1e9         # fin del último giro (reloj de ROS)
        self._turn_progress = 0.0
        self._turn_goal = 0.0
        self._turn_by_imu = False
        self._v_cmd = 0.0
        self._v_steady_since = 0.0

        # ---------- ROS ----------
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(NavStatus, '/navigation/status', 10)
        # mapa en JSON para el panel nav_monitor (caid_teleop)
        self.map_pub = self.create_publisher(String, '/navigation/map', 10)
        self.tf_pub = TransformBroadcaster(self) if self.publish_tf else None
        # La ESP32 publica en best effort: un suscriptor RELIABLE no la recibe.
        # sensor_data (best effort) acepta publicadores best effort y reliable.
        self.create_subscription(Float32MultiArray, '/ultrasonic', self._on_us,
                                 qos_profile_sensor_data)
        self.create_subscription(Int32MultiArray, '/wheel_ticks', self._on_ticks,
                                 qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self._on_imu, qos_profile_sensor_data)
        self.create_subscription(ArrowDetectionArray, '/perception/arrows', self._on_arrows, 10)
        self.create_subscription(CubeDetection, '/perception/cube', self._on_cube, 10)
        self.create_subscription(NavCommand, '/navigation/command', self._on_cmd, 10)
        self.create_timer(1.0 / self.rate, self._loop)
        self.create_timer(0.1, self._publish_status)
        self.create_timer(0.5, self._publish_map)

        self.get_logger().info(
            f'navigation_node listo (celda {self.cell} m, odometría {self.odom_mode}, '
            f'giros por {self.turn_mode}, pasar de largo por pasillos: {self.pass_through})')

    # ================= helpers =================
    def _p(self, name, default):
        desc = ParameterDescriptor(dynamic_typing=True)
        return self.declare_parameter(name, default, desc).value

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _reset_pose(self):
        self.cell_xy = START
        self.heading = 0
        self.offset = 0.0           # avance desde el centro de cell_xy, en el rumbo actual [m]
        # yaw del IMU que corresponde al rumbo actual (se toma al llegar el primer dato:
        # el robot arranca alineado con el laberinto)
        self.yaw_target = None

    def _reset_map(self):
        self._reset_pose()
        self.visited = {START}
        # La entrada siempre está abierta (por definición). Antes dependía del
        # frontal: con el robot un poco adelantado leía 44 cm < front_wall_max,
        # creía la entrada cerrada, daba EXPLORED_ALL sin moverse y la misión
        # salteaba todos los colores.
        self.edges = {edge(START, FIRST_CELL)}     # pasos abiertos entre celdas vecinas
        self.arrows = {}            # (celda, color) -> rumbo absoluto
        self.arrow_votes = {}       # (celda, color) -> votos por rumbo [N, E, S, O]
        self.arrows_used = set()    # celdas cuya flecha ya se siguió en este EXPLORE
        self.pending = {}           # color -> (t, rumbo absoluto): flechas sin posición
        self.cube_cells = {}        # color -> celda donde se vio ese cubo
        self.blocked = set()        # pasos donde se trabó: no se vuelven a abrir con el sensor
        self.react_arrows = {}
        self.loop_seen = set()
        self.hand_now = getattr(self, 'hand', 'right')
        self.turn_fails = {}        # (celda, rumbo) -> giros trabados hacia ahí
        self.outside = set()        # celdas que resultaron afuera del laberinto

    def _start(self, phase):
        self.phase = phase
        self._phase_t0 = self._now()
        self._turn_progress = 0.0
        self._prog_t = None

    def _neighbor(self, rel):
        return step(self.cell_xy, self.heading + rel)

    def _rel_to(self, target):
        d = (target[0] - self.cell_xy[0], target[1] - self.cell_xy[1])
        if d not in DXY:
            self.get_logger().error(f'{target} no es vecina de {self.cell_xy}')
            return None
        return {0: 0, 1: 1, 2: 2, 3: -1}[(DXY.index(d) - self.heading) % 4]

    def _open_neighbors(self, cell):
        return [n for n in (step(cell, h) for h in range(4)) if edge(cell, n) in self.edges]

    def _bfs(self, start, is_goal):
        prev = {start: None}
        q = deque([start])
        while q:
            c = q.popleft()
            if is_goal(c):
                path = []
                while c is not None:
                    path.append(c)
                    c = prev[c]
                return path[::-1]
            for n in self._open_neighbors(c):
                if n not in prev:
                    prev[n] = c
                    q.append(n)
        return None

    def _is_frontier(self, cell):
        return any(n not in self.visited for n in self._open_neighbors(cell))

    def _store_arrow(self, cell, color, abs_dir):
        if self.arrows.get((cell, color)) != abs_dir:
            self.arrows[(cell, color)] = abs_dir
            self.get_logger().info(f'Flecha {color} en {cell}: rumbo {abs_dir}')

    def _target_seen(self):
        """
        Cubo buscado visto, fresco y alineado: adelante en el mismo pasillo.

        El acercamiento va derecho (solo x): un cubo visto en diagonal (otro
        pasillo, por un hueco) o lejos lo llevaría contra una pared, donde se queda
        quieto hasta el timeout de la misión y vuelve a empezar. Si no está
        alineado se sigue explorando: _on_cube ya guardó su celda y la exploración
        va hacia ella, y al llegar queda adelante.
        """
        det = self.cubes.get(self.target)
        return (det is not None and self._now() - det[0] <= self.app_fresh
                and det[1] <= self.target_max_x and abs(det[2]) <= self.target_max_y)

    def _imu_ok(self):
        return (self.imu_status == 2 and self.imu_t is not None
                and self._now() - self.imu_t <= self.imu_timeout)

    def _yaw_now(self):
        """
        Yaw estimado en este instante.

        El dato llega con retardo (WiFi + filtro del chip): mientras viaja, el robot
        sigue girando a yaw_rate. Sin esta predicción, el giro de 90° se pasa ω·τ.
        """
        age = min(0.2, self._now() - self.imu_t + self.imu_latency)
        return self.yaw + self.yaw_rate * age

    def _lateral_error(self):
        """Desvío lateral [m] (> 0: más cerca de la derecha) y si se ven las dos paredes."""
        l, r = self.left, self.right
        lw = l is not None and l < self.side_wall
        rw = r is not None and r < self.side_wall
        if lw and rw:
            return (l - r) / 2.0, True
        # con una sola pared se usa la distancia que da estar centrado (side_target)
        if lw:
            return l - self.side_target, False
        if rw:
            return self.side_target - r, False
        return None, False

    # ================= callbacks =================
    def _on_us(self, msg):
        if len(msg.data) < 3:
            return
        self.front, self.left, self.right = [d if d >= 0.0 else None for d in msg.data[:3]]
        self._us_t = self._now()
        self._us_hist.append((self.front, self.left, self.right))
        f, prev = self.front, self._front_raw_prev
        if f is not None and prev is not None and abs(f - prev) <= self.front_jump:
            self._front_steady += 1
        else:
            self._front_steady = 0
        self._front_raw_prev = f
        self._learn_side_target()
        self._update_centering()
        if self.odom_mode == 'fused':
            self._front_fix()
            self._edge_fix()

    def _on_imu(self, msg):
        """
        Rumbo y giro del /imu de la ESP32.

        El firmware manda el rumbo envuelto en [-π, π]. El control y los giros
        necesitan un rumbo continuo (un giro de 90° que cruza ±180° no puede
        saltar 360°): se suma la diferencia envuelta con la muestra anterior.
        Entre dos muestras (50 ms) el robot gira mucho menos de 180°, así que la
        diferencia envuelta es siempre la real.
        """
        q = msg.orientation
        raw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        if self._yaw_raw is None:
            self.yaw = raw
        else:
            d = raw - self._yaw_raw
            self.yaw += math.atan2(math.sin(d), math.cos(d))
        self._yaw_raw = raw
        self.yaw_rate = float(msg.angular_velocity.z)
        self.imu_status = 2                 # el firmware publica solo con el IMU calibrado
        self.imu_t = self._now()

    def _learn_side_target(self):
        """
        Aprende la distancia lateral de estar centrado.

        Con las dos paredes a la vista, (izq + der)/2 es exactamente esa distancia
        (no depende de dónde esté el robot). Con una sola pared el centrado la
        necesita: si maze.side_target está mal medido, el robot va corrido.
        """
        l, r = self.left, self.right
        if (self.learn_side and self.phase == Phase.MOVE and l is not None and r is not None
                and l < self.side_wall and r < self.side_wall):
            c = (l + r) / 2.0
            if 0.02 < c < self.side_wall:
                self.side_target += 0.1 * (c - self.side_target)

    def _front_trusted(self):
        """
        Lectura frontal creíble: no es un pico suelto.

        Antes, una sola lectura falsa <= front_stop en medio de un pasillo libre
        hacía 'llegar por pared': el paso de adelante quedaba en blocked para
        siempre y, sin otra salida, el robot daba media vuelta.
        """
        return self._front_steady >= self.front_confirm

    def _facing_corridor(self):
        """
        ¿El robot mira derecho por el pasillo? (para confiar en el frontal).

        El centrado inclina el robot hasta max_correction_deg. Inclinado, el cono de
        ±8° del HC-SR04 llega a ver de reojo una pared de la columna de al lado (a
        0.7 m, ~15° alcanzan) y esa lectura no es la pared de enfrente: la
        corrección movería el avance varios cm para el lado equivocado.
        Sin IMU no se sabe el rumbo y se confía (como antes).
        """
        if not self._imu_ok() or self.yaw_target is None:
            return True
        return abs(self._yaw_now() - self.yaw_target) <= self.front_max_yaw

    def _motor_speed(self, v):
        """Velocidad que da el firmware para un comando v (sin speed_scale), con signo."""
        a = abs(v)
        if a < 1e-3:
            return 0.0
        if self.motor_min_frac <= 0.0:
            return v
        vm = self.motor_max_speed
        real = self.motor_min_frac * vm + (1.0 - self.motor_min_frac) * min(a, vm)
        return math.copysign(real, v)

    def _front_fix(self):
        """
        Corrige la distancia recorrida con la pared de enfrente (odometría 'fused').

        Sin encoders, el avance se integra como velocidad pedida x tiempo, y la
        velocidad real depende de la batería y del piso. Pero cuando hay una pared
        adelante, el ultrasónico frontal mide la posición absoluta: los centros de
        celda están en f = front_stop + k·cell. Se redondea k y se corrige el avance
        hacia lo medido (filtro complementario). De paso, la pendiente de f da la
        velocidad real y se ajusta odom.speed_scale.
        """
        f, t = self.front, self._now()
        if (self.phase != Phase.MOVE or f is None or f > self.front_odom_max
                or self._v_cmd <= 0.0 or not self._facing_corridor()
                or not self._front_trusted()):
            self._front_prev = None
            return
        v = self._motor_speed(self._v_cmd) * self.speed_scale
        f_eff = f - v * self.us_latency           # dónde está ahora, no cuando midió
        k = max(0, round((f_eff + self.offset - self.front_stop) / self.cell))
        meas = self.front_stop + k * self.cell - f_eff
        self.offset += self.odom_gain * (meas - self.offset)
        # Velocidad real = pendiente de f, en ventanas de 0.5 s: entre dos lecturas
        # seguidas el robot avanza ~1.5 cm y el ruido del sensor (~0.3 cm) daría
        # ±25 %; en 0.5 s avanza ~6 cm y el error baja a ~5 %. Solo a velocidad de
        # crucero constante: al frenar, la inercia haría salir la escala alta.
        steady = (self._v_cmd == self.v_cruise and t - self._v_steady_since >= 0.5)
        if not steady:
            self._front_prev = None
            return
        if self._front_prev is None:
            self._front_prev = (t, f)
            return
        t0, f0 = self._front_prev
        if t - t0 >= 0.5:
            ratio = (f0 - f) / (t - t0) / self._motor_speed(self._v_cmd)
            if self.adapt_scale and 0.4 < ratio < 1.6:
                self.speed_scale += 0.2 * (ratio - self.speed_scale)
            self._front_prev = (t, f)

    def _edge_fix(self):
        """
        Corrige la distancia recorrida con el borde de una abertura lateral.

        Cuando un ultrasónico lateral pasa de "pared" a "abierto", el sensor acaba
        de cruzar el borde entre dos celdas: el robot está a cell/2 + margen del
        centro de la celda anterior (mismo redondeo por celdas que con la pared de
        enfrente). Sirve en pasillos largos sin pared adelante, justo antes de
        llegar a la bifurcación donde va a girar.
        """
        if self.phase != Phase.MOVE or self._v_cmd <= 0.0:
            self._side_prev = [None, None]
            return
        for i, d in enumerate((self.left, self.right)):
            wall = None if d is None else d < self.side_wall
            if self._side_prev[i] is True and wall is False:
                v_real = self._motor_speed(self._v_cmd) * self.speed_scale
                phase = self.cell / 2.0 + self.edge_margin + v_real * self.us_latency
                k = round((self.offset - phase) / self.cell)
                meas = phase + k * self.cell
                if abs(meas - self.offset) < 0.35 * self.cell:
                    self.offset = meas
            self._side_prev[i] = wall

    def _update_centering(self):
        """PD con los ultrasónicos: solo se usa si no hay IMU."""
        e, _ = self._lateral_error()
        if e is None:
            self.w_center, self._prev_e = 0.0, None
            return

        if abs(e) < self.dead:
            e = 0.0
        t = self._now()
        de = 0.0
        if self._prev_e is not None and t > self._prev_t:
            de = (e - self._prev_e) / (t - self._prev_t)
        self._prev_e, self._prev_t = e, t
        w = self.kp * e + self.kd * de
        self.w_center = max(-self.w_max, min(self.w_max, w))

    def _on_ticks(self, msg):
        d = list(msg.data)
        if len(d) >= 4:                         # [FL, FR, RL, RR]: promedio por lado
            self.ticks = ((d[0] + d[2]) / 2.0, (d[1] + d[3]) / 2.0)
        elif len(d) >= 2:                       # [izq, der]
            self.ticks = (d[0], d[1])

    def _on_arrows(self, msg):
        if self.phase == Phase.TURN:        # la dirección relativa cambia mientras gira
            return
        # una imagen tomada durante el giro (o antes) que llega después: su dirección
        # relativa y su posición son de otra orientación. Se usa la marca de tiempo
        # de la imagen, no la de llegada.
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp and stamp < self._turn_end_t + self.arrow_turn_guard:
            return
        for a in msg.arrows:
            rel = ARROW_REL.get(a.direction)
            color = a.color.strip().lower()
            if color and rel is None and a.confidence >= self.arrow_min_conf:
                if not self.target or color == self.target:
                    self._unknown_arrow_t = self._now()   # se ve, falta el sentido
                continue
            if rel is None or not color or a.confidence < self.arrow_min_conf:
                continue
            abs_dir = (self.heading + rel) % 4
            if self.reactive:
                # se guarda la última vista de cada color: vale para el próximo cruce
                if (not a.position_valid
                        or math.hypot(a.position.x, a.position.y) <= self.arrow_max_dist):
                    y = a.position.y if a.position_valid else None
                    self.react_arrows[color] = (self._now(), abs_dir, y)
                continue
            if a.position_valid and math.hypot(a.position.x, a.position.y) > self.arrow_max_dist:
                continue                    # muy lejos para ubicarla (la misión sí la usa)
            if a.position_valid and a.position.x > 0.0:
                cell = self._arrow_cell(a.position.x, a.position.y)
                if cell != START:
                    self._vote_arrow(cell, color, abs_dir)
            else:
                self.pending[color] = (self._now(), abs_dir)

    def _arrow_cell(self, x, y):
        return arrow_cell(self.cell_xy, self.heading, self.offset, self.cell, x, y)

    def _vote_arrow(self, cell, color, abs_dir):
        votes = self.arrow_votes.setdefault((cell, color), [0, 0, 0, 0])
        votes[abs_dir] += 1
        best = max(range(4), key=votes.__getitem__)
        if votes[best] >= self.arrow_min_votes:
            self._store_arrow(cell, color, best)

    def _on_cube(self, msg):
        color = msg.color.strip().lower()
        if msg.found and msg.position_valid and color and msg.confidence >= self.cube_min_conf:
            self.cubes[color] = (self._now(), msg.position.x, msg.position.y)
            # se recuerda dónde está cada cubo, también los que no se buscan ahora:
            # al buscarlo después se va directo (si no, la celda ya figura visitada
            # y la exploración no vuelve a pasar por ahí)
            if self.phase != Phase.TURN:
                cell = self._point_cell(msg.position.x, msg.position.y)
                if self.cube_cells.get(color) != cell:
                    self.cube_cells[color] = cell
                    self.get_logger().info(f'Cubo {color} en {cell}')

    def _point_cell(self, x, y):
        """Celda que contiene el punto (x, y) de base_link."""
        c = self.cell
        hx, hy = DXY[self.heading]
        lx, ly = DXY[(self.heading + 3) % 4]
        px = self.cell_xy[0] + (self.offset + x) / c * hx + y / c * lx
        py = self.cell_xy[1] + (self.offset + x) / c * hy + y / c * ly
        return (int(round(px)), int(round(py)))

    def _on_cmd(self, msg):
        if msg.reset_map:
            self._reset_map()
        elif msg.reset_pose:
            self._reset_pose()
        self.target = msg.target_color.strip().lower()
        m = msg.mode

        if m == NavCommand.HOLD:
            self.mode = m
            self.status, self.detail = NavStatus.HOLDING, 'HOLD por comando'
            self._start(Phase.HOLD)
        elif m == NavCommand.APPROACH:
            self.mode = m
            self.status, self.detail = NavStatus.APPROACHING, f'acercándome al cubo {self.target}'
            self._start(Phase.APPROACH)
        elif m in (NavCommand.EXPLORE, NavCommand.RETURN, NavCommand.GOTO):
            self.mode = m
            if m == NavCommand.EXPLORE:
                self.arrows_used = set()
                self._explore_pass = 1
            self.goal = START if m == NavCommand.RETURN else (msg.goal_x, msg.goal_y)
            # el estado pasa ya a "en curso": si quedara el terminal de la orden
            # anterior (p. ej. EXPLORED_ALL), la misión lo tomaría como respuesta a esta
            self.status = {NavCommand.EXPLORE: NavStatus.EXPLORING,
                           NavCommand.RETURN: NavStatus.RETURNING}.get(m, NavStatus.GOING)
            self.detail = 'orden recibida'
            if self.phase in (Phase.HOLD, Phase.APPROACH):
                self._resume()
        else:
            self.get_logger().warn(f'Modo desconocido: {m}')
            return
        self.get_logger().info(
            f'Comando: modo {m} color "{self.target}" '
            f'(reset_map={msg.reset_map}, reset_pose={msg.reset_pose})')
        self._publish_status()

    def _resume(self):
        """Antes de decidir, volver al centro de la celda si quedó corrido."""
        self._start(Phase.BACKUP if abs(self.offset) > self.app_tol else Phase.SETTLE)

    # ================= lazo principal =================
    def _tick_delta(self):
        if self.ticks is None:
            return 0.0
        if self._last_ticks is None:
            self._last_ticks = self.ticks
            return 0.0
        d = ((self.ticks[0] - self._last_ticks[0]) + (self.ticks[1] - self._last_ticks[1])) / 2.0
        self._last_ticks = self.ticks
        return d

    def _dist_step(self, dt, dticks):
        """Avance lineal desde el ciclo anterior, con el signo del último comando."""
        if self.odom_mode == 'ticks':
            mag = dticks * self.m_per_tick
        else:                                   # time y fused
            mag = abs(self._motor_speed(self._v_cmd)) * self.speed_scale * dt
        return math.copysign(mag, self._v_cmd) if self._v_cmd != 0.0 else 0.0

    def _steer(self, dt, align=False, lateral=True):
        """
        Velocidad angular para ir derecho por el pasillo.

        Con IMU: ω = k_heading·(θ_ref + corr − θ), corr = clamp(k_lateral·e).
        Lazo interno de rumbo (rápido, medido por el giróscopo) y lazo externo
        lateral (lento, medido por los ultrasónicos): el desvío lateral pide un
        ángulo de aproximación acotado, y el rumbo lo sigue. Ecuación del conjunto
        (ẏ = v·ψ):  ÿ + k_h·ẏ + k_h·k_l·v·y = 0  ->  ζ = k_h / (2·sqrt(k_h·k_l·v)),
        con k_h = 4, k_l = 6, v = 0.15: ζ ≈ 1 (sin oscilar).

        Alineación (align): si el giróscopo derivó, θ_ref quedó corrido δ del eje
        real del pasillo; en régimen el lazo lateral lo compensa con corr = −δ. Con
        una pared a la vista, integrar corr en θ_ref lleva δ a cero (acción integral).
        Solo con error lateral chico, para no confundir la transición después de un
        giro con deriva.
        """
        if not (self._imu_ok() and self.yaw_target is not None):
            return self.w_center if lateral else 0.0
        corr = 0.0
        if lateral:
            e, both = self._lateral_error()
            if e is not None:
                if abs(e) < self.dead:
                    e = 0.0
                corr = max(-self.max_corr, min(self.max_corr, self.k_lat * e))
                if align and abs(e) < self.align_max_e:
                    # con una sola pared, e depende de side_target (aprendido): la mitad
                    rate = self.align_rate if both else 0.5 * self.align_rate
                    self.yaw_target += rate * corr * dt
        w = self.k_head * (self.yaw_target + corr - self._yaw_now())
        return max(-self.w_max, min(self.w_max, w))

    def _loop(self):
        t = self._now()
        dt = t - self._last_loop_t
        self._last_loop_t = t
        dticks = self._tick_delta()
        if self.yaw_target is None and self._imu_ok():
            self.yaw_target = self.yaw
            self.get_logger().info(f'IMU listo: yaw {math.degrees(self.yaw):.1f}° = rumbo 0')

        # EXPLORE termina sola al ver el cubo buscado
        if (self.mode == NavCommand.EXPLORE and self.phase in (Phase.MOVE, Phase.SETTLE)
                and self._target_seen()):
            self.mode = NavCommand.HOLD
            self.status = NavStatus.TARGET_FOUND
            self.detail = f'veo el cubo {self.target}'
            self.get_logger().info(self.detail)
            self._start(Phase.HOLD)

        tw = Twist()
        if self._link_pause(dt):
            pass                        # sin datos de la ESP32: quieto (tw = 0)
        elif self.phase == Phase.MOVE:
            tw = self._step_move(dt, dticks)
        elif self.phase == Phase.TURN:
            tw = self._step_turn(dt, dticks)
        elif self.phase == Phase.APPROACH:
            tw = self._step_approach(dt, dticks)
        elif self.phase == Phase.BACKUP:
            tw = self._step_backup(dt, dticks)
        elif self.phase == Phase.SETTLE and t - self._phase_t0 >= self.settle_time:
            self._decide()

        if tw.linear.x != self._v_cmd:
            self._v_steady_since = t
        self._v_cmd = tw.linear.x
        self.cmd_pub.publish(tw)        # siempre, incluso ceros: watchdog de la ESP32
        self._publish_tf()

    def _link_pause(self, dt):
        """
        Frena si no llegan datos de la ESP32 (WiFi cortado, placa reiniciándose).

        Sin ultrasónicos ni IMU el robot avanza y gira a ciegas: un giro "por
        tiempo" queda torcido y el avance por tiempo cuenta celdas que no recorrió
        (la ESP32 ya frenó sola por su watchdog). Mejor quedarse quieto y seguir
        cuando vuelvan. Si falta solo el IMU más de link.imu_wait s, se sigue sin
        él (centrado por ultrasónicos, giro por tiempo).
        """
        if self.phase not in (Phase.MOVE, Phase.TURN, Phase.APPROACH, Phase.BACKUP):
            self._link_paused = False
            return False
        now = self._now()
        us_lost = self._us_t is None or now - self._us_t > self.link_timeout
        imu_age = None if self.imu_t is None else now - self.imu_t
        # mismo umbral que _imu_ok (imu.timeout): si no, el giro pasa a "por tiempo"
        # antes de que llegue la pausa
        imu_lost = (self.turn_mode == 'imu' and imu_age is not None
                    and self.imu_timeout < imu_age <= self.imu_timeout + self.link_imu_wait)
        lost = us_lost or imu_lost
        if lost:
            self._phase_t0 += dt        # en pausa no corre el timeout del giro
            self._turn_prog_t += dt
            if not self._link_paused:
                self._link_paused = True
                self._pause_detail = self.detail
                que = ' y '.join(n for n, f in (('ultrasónicos', us_lost), ('IMU', imu_lost)) if f)
                self.detail = f'sin datos de la ESP32 ({que}): pausa'
                self.get_logger().warn(f'Sin datos de la ESP32 ({que}): freno y espero')
        elif self._link_paused:
            self._link_paused = False
            self.detail = self._pause_detail
            self.get_logger().info('Volvieron los datos de la ESP32: sigo')
        return lost

    # ---------- primitivas de movimiento ----------
    def _stalled(self, dticks):
        """
        Detecta si manda moverse y el robot no se mueve hace stall.time s.

        La odometría es por tiempo: si el robot choca una pared en ángulo (el
        frontal no la ve) sigue "avanzando" en la cuenta, llega a celdas que no
        recorrió y vuelve a mandar adelante contra la pared. El avance real se mide
        con el frontal (si ve una pared a menos de odom.front_max) o, si no, con
        los encoders. Sin ninguno de los dos no se puede saber y se confía.
        """
        now = self._now()
        f = self.front
        f_ok = f is not None and f < self.front_odom_max
        d = (self._v_cmd > 0.0) - (self._v_cmd < 0.0)   # +1 adelante, -1 atrás
        if self._prog_t is None or d == 0:
            moved = True
        elif f_ok and self._prog_front is not None:
            if d > 0 and f > self._prog_front + 0.05:
                # el frontal subió de golpe (ahora ve otra pared, o un eco suelto): la
                # referencia vieja ya no sirve. En la pista avanzaba de 78 a 53 cm y lo
                # daba por trabado porque comparaba contra 50 cm de antes.
                self._prog_front = f
            # adelante el frontal tiene que bajar; para atrás, subir
            moved = d * (self._prog_front - f) > self.stall_dist
        elif f_ok:
            moved = True                        # recién empieza a ver la pared
        elif self.ticks is not None:
            self._prog_ticks += abs(dticks)
            moved = self._prog_ticks >= self.stall_ticks
        else:
            moved = True
        if moved:
            self._prog_t, self._prog_offset, self._prog_ticks = now, self.offset, 0.0
            self._prog_front = f if f_ok else None
            return False
        return now - self._prog_t > self.stall_time

    def _recover(self, why):
        """Trabado avanzando: anota el paso como cerrado, retrocede y vuelve a decidir."""
        if self._prog_offset >= self.cell / 2.0:
            # el último avance real ya lo había metido en la celda siguiente
            prev = self.cell_xy
            self.cell_xy = step(prev, self.heading)
            self.edges.add(edge(prev, self.cell_xy))
            self.visited.add(self.cell_xy)
        ahead = step(self.cell_xy, self.heading)
        e = edge(self.cell_xy, ahead)
        self.edges.discard(e)
        self.blocked.add(e)
        self.detail = f'trabado ({why}): retrocedo y busco otro camino'
        self.get_logger().warn(f'celda {self.cell_xy}: {self.detail}')
        if self.reactive:
            self._avoid_next = {0}
        return self._start_nudge()

    def _start_nudge(self):
        """Destrabe: retrocede stall.backup (si no puede, avanza) y vuelve a decidir."""
        self._nudge, self._nudge_try = True, 0
        self.offset = self.stall_backup         # BACKUP lleva el avance a 0: retrocede esto
        self._start(Phase.BACKUP)
        return Twist()

    def _near_side(self):
        """+1 si está pegado a la pared izquierda, -1 a la derecha, 0 si no."""
        l, r = self.left, self.right
        if l is not None and l < self.side_close and (r is None or l <= r):
            return 1
        if r is not None and r < self.side_close:
            return -1
        return 0

    def _step_move(self, dt, dticks):
        if self._stalled(dticks):
            return self._recover(f'no avanza hace {self.stall_time:.1f} s')
        self.offset += self._dist_step(dt, dticks)
        f = self.front
        if f is not None and f <= self.front_stop and self._front_trusted():
            return self._arrive(by_wall=True)
        # Llega al centro un poco antes de que el avance marque una celda: al frenar
        # el robot sigue ~v·stop_lead por inercia y ese tramo no se integra (en
        # SETTLE el avance vuelve a 0). Sin esto queda ~2 cm pasado en cada parada;
        # después de girar, ese error es lateral y en una celda sin paredes al
        # costado no hay con qué corregirlo antes del próximo giro en el lugar.
        lead = abs(self._motor_speed(self._v_cmd)) * self.speed_scale * self.move_stop_lead
        if self.offset + lead >= self.cell:
            tw = self._arrive(by_wall=False)
            if tw is not None:
                return tw                       # se detiene (si no, sigue de largo)

        v = self.v_cruise
        if f is not None:
            v = min(v, max(0.05, 1.5 * (f - self.front_stop)))   # frena al acercarse a una pared
        tw = Twist()
        tw.linear.x = v
        tw.angular.z = self._steer(dt, align=True)
        return tw

    def _arrive(self, by_wall):
        """Llegó al centro de una celda. Devuelve None si sigue de largo por un pasillo."""
        # si una pared lo frenó antes de media celda, sigue en la misma celda (y se re-sincroniza)
        if not (by_wall and self.offset < self.cell / 2.0):
            prev = self.cell_xy
            self.cell_xy = step(prev, self.heading)
            self.edges.add(edge(prev, self.cell_xy))
            self.visited.add(self.cell_xy)
        else:
            # iba hacia un paso que el mapa daba por abierto y hay pared: una lectura
            # ultrasónica falsa (eco perdido) lo agregó. Si no se borra, vuelve a
            # intentar por ahí para siempre.
            ahead = step(self.cell_xy, self.heading)
            if edge(self.cell_xy, ahead) in self.edges:
                self.edges.discard(edge(self.cell_xy, ahead))
                # y no se vuelve a abrir con el sensor: si el robot quedó corrido en
                # la celda, el lateral "ve abierto" ese mismo paso, gira, choca de
                # nuevo y daba vueltas en el lugar para siempre
                self.blocked.add(edge(self.cell_xy, ahead))
                self.get_logger().warn(
                    f'Pared entre {self.cell_xy} y {ahead}: la saco del mapa')

        if not by_wall and self._in_corridor():
            # Pasillo recto: paredes a los dos lados y adelante libre. No hace falta
            # frenar para decidir; se decide en movimiento y, si es seguir derecho,
            # pasa de largo. Si la decisión es girar, frena y vuelve a decidir quieto.
            opened = self._sense_cell()
            saved = set(self.arrows_used)
            rel = self._choose()
            if rel == 0:
                self.get_logger().info(
                    f'celda {self.cell_xy} rumbo {self.heading}: pasillo, sigo ({self.detail})')
                self.offset -= self.cell
                return None
            self.arrows_used = saved
            if rel is None:
                # se detiene acá (EXPLORED_ALL, llegó, vio el cubo): el avance pasa a
                # medirse desde el centro de esta celda. Si quedara en ~1 celda, la
                # orden siguiente (_resume) retrocedería una celda entera creyendo
                # que el robot quedó corrido, y el mapa quedaría desfasado.
                self.offset -= self.cell
                self._execute(None, opened)
                return Twist()
        self.offset = 0.0
        self._start(Phase.SETTLE)
        return Twist()

    def _in_corridor(self):
        """Paredes claras a ambos lados y frente libre: no hay nada que decidir."""
        if not self.pass_through or self.mode not in (NavCommand.EXPLORE, NavCommand.RETURN,
                                                      NavCommand.GOTO):
            return False
        l, r, f = self.left, self.right, self.front
        return (self.cell_xy != START and not self.pending
                and l is not None and l < 0.8 * self.side_wall
                and r is not None and r < 0.8 * self.side_wall
                and f is not None and f > 1.3 * self.front_wall)

    def _turn_total(self):
        n = 2 if self._turn_rel == 2 else 1
        return (self.ticks_90 if self.turn_mode == 'ticks' else self.time_90) * n

    def _begin_turn(self, rel):
        self._turn_rel = rel
        delta = math.pi if rel == 2 else -rel * math.pi / 2.0   # izquierda = yaw positivo
        if self.yaw_target is not None:
            self._turn_goal = self.yaw_target + delta
        self._turn_prog_t = self._now()
        self._turn_by_imu = (self.turn_mode == 'imu' and self._imu_ok()
                             and self.yaw_target is not None)
        if self.turn_mode == 'imu' and not self._turn_by_imu and not self._imu_warned:
            self._imu_warned = True
            self.get_logger().warn('Sin datos del IMU (/imu): giro por tiempo (turn.time_90)')
        self._start(Phase.TURN)

    def _step_turn(self, dt, dticks):
        n = 2 if self._turn_rel == 2 else 1
        if self._turn_by_imu and not self._imu_ok():
            self.get_logger().warn('Se cortó el IMU en medio del giro: sigo por tiempo')
            self._turn_by_imu = False

        w = self.w_turn if self._turn_rel in (-1, 2) else -self.w_turn
        if self._turn_by_imu:
            # Frena antes: el robot sigue girando ~stop_lead s después de mandar 0
            # (inercia de motores y chasis). Se compara el objetivo con dónde va a
            # quedar, no con dónde está.
            err = self._turn_goal - (self._yaw_now() + self.yaw_rate * self.stop_lead)
            # Pasado del objetivo: termina, no invierte. El firmware lleva cualquier
            # giro a >= 80 % de potencia y da un empujón al 100 % al cambiar de
            # sentido: corregir hacia atrás va y viene (ruido, giro torcido hasta el
            # timeout). Lo que sobró lo corrige suave el control de rumbo del avance
            # (yaw_target queda en _turn_goal).
            overshoot = err * w < 0.0
            done = abs(err) <= self.turn_tol or overshoot
            w = max(-self.w_turn, min(self.w_turn, self.turn_kp * err))
            if abs(w) < self.w_turn_min:
                w = math.copysign(self.w_turn_min, err)
        else:
            self._turn_progress += dticks if self.turn_mode == 'ticks' else dt
            done = self._turn_progress >= self._turn_total()

        timed_out = False
        now = self._now()
        if self._turn_by_imu:
            # Con IMU, trabado = no gira (sin avance stall.time s), no "tardó mucho": en
            # la pista giraba a ~23°/s y la media vuelta se cortaba por tiempo, se daba
            # por trabada y terminaba cerrando todas las direcciones.
            if abs(self.yaw_rate) >= 0.15:
                self._turn_prog_t = now
            stuck = now - self._turn_prog_t > self.stall_time
            too_long = now - self._phase_t0 > 8.0 * self.time_90 * n
        else:
            stuck, too_long = False, now - self._phase_t0 > 3.0 * self.time_90 * n
        if not done and (stuck or too_long):
            self.get_logger().warn('Giro trabado: no gira' if stuck
                                   else 'Giro terminado por timeout')
            done = timed_out = True

        if done and timed_out and self._turn_by_imu and self.yaw_target is not None:
            # Se trabó (una esquina contra la pared): darlo por hecho dejaba el mapa
            # rotado. Se toma el rumbo real, redondeado a 90°, se retrocede un poco y
            # se vuelve a decidir desde ahí.
            wanted = (self.heading + self._turn_rel) % 4
            if self.reactive:
                self._avoid_next = {self._turn_rel}
            k = int(round((self._yaw_now() - self.yaw_target) / (math.pi / 2.0)))
            k = max(-2, min(2, k))
            rel = {0: 0, 1: -1, -1: 1, 2: 2, -2: 2}[k]
            key = (self.cell_xy, wanted)
            self.turn_fails[key] = self.turn_fails.get(key, 0) + 1
            if self.turn_fails[key] >= 2:
                # dos veces sin poder girar hacia ahí desde esta celda: ese camino
                # queda cerrado (la segunda pasada lo vuelve a intentar)
                e = edge(self.cell_xy, step(self.cell_xy, wanted))
                self.edges.discard(e)
                self.blocked.add(e)
                self.get_logger().warn(
                    f'celda {self.cell_xy}: no puedo girar hacia el rumbo {wanted}: '
                    f'busco otro camino')
            self.heading = (self.heading + rel) % 4
            self.yaw_target += k * math.pi / 2.0
            self._turn_end_t = self._now()
            self.pending.clear()
            self.detail = f'giro trabado (giró {REL_NAME[rel]}): retrocedo y decido de nuevo'
            self.get_logger().warn(f'celda {self.cell_xy}: {self.detail}')
            return self._start_nudge()

        if done:
            self._turn_end_t = self._now()
            self.heading = (self.heading + self._turn_rel) % 4
            if self.yaw_target is not None:
                self.yaw_target = self._turn_goal
            self.pending.clear()
            self._prev_e = None
            self._front_prev = None
            self._side_prev = [None, None]
            self.offset = 0.0
            self._start(Phase.MOVE)
            return Twist()

        tw = Twist()
        tw.angular.z = w
        return tw

    def _step_backup(self, dt, dticks):
        if self._stalled(dticks):
            if self._nudge and self._nudge_try == 0:
                # no puede ir para atrás (algo detrás, una rueda contra la pared):
                # prueba para adelante
                self._nudge_try = 1
                self.offset = -self.stall_backup
                self._prog_t = None
                self.detail = 'no puedo ir para atrás: pruebo para adelante'
                self.get_logger().warn(f'celda {self.cell_xy}: {self.detail}')
                return Twist()
            self.get_logger().warn(f'celda {self.cell_xy}: tampoco me puedo mover: '
                                   f'decido desde acá')
            self._nudge = False
            self.offset = 0.0
            self._start(Phase.SETTLE)
            return Twist()
        before = self.offset
        self.offset += self._dist_step(dt, dticks)
        crossed = before != 0.0 and (before > 0.0) != (self.offset > 0.0)
        if abs(self.offset) <= self.app_tol or crossed:
            self.offset = 0.0
            self._nudge = False
            self._start(Phase.SETTLE)
            return Twist()
        tw = Twist()
        tw.linear.x = -self.v_backup if self.offset > 0.0 else self.v_backup
        tw.angular.z = self._steer(dt, lateral=False)   # marcha atrás: solo mantener el rumbo
        side = self._near_side() if self._nudge else 0
        if side:
            # Pegado a un costado: girar en el lugar choca la esquina. Para atrás con la
            # trompa hacia la pared (o para adelante con la trompa hacia afuera) el
            # centro se corre hacia el medio; después el control de rumbo endereza.
            back = tw.linear.x < 0.0
            tw.angular.z = self.nudge_turn * (side if back else -side)
        return tw

    def _step_approach(self, dt, dticks):
        now = self._now()
        det = self.cubes.get(self.target)
        fresh = det is not None and now - det[0] <= self.app_fresh

        if not fresh:
            last_seen = det[0] if det is not None else self._phase_t0
            if now - max(last_seen, self._phase_t0) > self.app_lost:
                self.mode = NavCommand.HOLD
                self.status = NavStatus.APPROACH_FAILED
                self.detail = f'perdí el cubo {self.target}'
                self.get_logger().warn(self.detail)
                self._start(Phase.HOLD)
            return Twist()              # sin detección fresca: espera quieto

        self.offset += self._dist_step(dt, dticks)
        e = det[1] - self.grasp_x
        # Pasado un poco (e < 0) también vale: el brazo llega. Corregir hacia atrás
        # con el firmware (>= 60 % de potencia y empujón al 100 % al cambiar de
        # sentido) va y viene sin llegar nunca a 1 cm.
        if -self.app_over <= e <= self.app_tol:
            return self._approach_end(True, f'cubo {self.target} a distancia de agarre')

        v = max(-self.app_vmax, min(self.app_vmax, self.app_kp * e))
        if v > 0.0 and self.front is not None and self.front <= self.front_stop:
            # algo adelante (la plataforma, una pared) y no puede avanzar más:
            # si el cubo quedó a tiro se agarra; si no, falla ya (antes esperaba
            # quieto hasta el timeout de la misión, 30 s)
            if e <= 2.0 * self.app_over:
                return self._approach_end(True, f'cubo {self.target} a tiro (frenado adelante)')
            return self._approach_end(False, f'no llego al cubo {self.target}: algo adelante')
        tw = Twist()
        tw.linear.x = v
        tw.angular.z = self._steer(dt)  # la base del brazo compensa el corrimiento lateral
        return tw

    def _approach_end(self, ok, detail):
        self.mode = NavCommand.HOLD
        self.status = NavStatus.APPROACH_DONE if ok else NavStatus.APPROACH_FAILED
        self.detail = detail
        (self.get_logger().info if ok else self.get_logger().warn)(detail)
        self._start(Phase.HOLD)
        return Twist()

    # ---------- decisión ----------
    def _us_median(self, i):
        vals = sorted(h[i] for h in self._us_hist if h[i] is not None)
        return vals[len(vals) // 2] if vals else None

    def _sense_cell(self):
        """Registra los pasos abiertos que ven los sensores. Devuelve los rel abiertos."""
        # mediana de las últimas lecturas: un eco suelto (un lateral que da "LIBRE" o
        # 2 m con pared al lado) inventaba una abertura y lo hacía doblar
        front, left, right = (self._us_median(i) for i in range(3))
        opened = []
        if front is not None and front > self.front_wall:
            opened.append(0)
        if right is not None and right > self.side_wall:
            opened.append(1)
        if left is not None and left > self.side_wall:
            opened.append(-1)

        at_start = self.cell_xy == START
        # En el INICIO solo cuenta la entrada: afuera todo se ve abierto. Pero si el
        # frontal ve una pared cerca, el robot no está afuera frente a la entrada sino
        # adentro de la primera celda (así arrancó en la pista): la entrada de adelante
        # no existe y se miran los costados, salvo los que dan a espacio abierto
        # (más de outside_dist: eso sí es afuera). Antes cerraba la entrada, se quedaba
        # sin salidas, se reubicaba y se iba del laberinto por un costado.
        # (con margen sobre front_stop: si todavía puede avanzar, primero avanza hasta
        # la pared y recién ahí decide; con front_wall, 44 cm al arrancar ya lo hacía
        # doblar sin avanzar)
        inside_start = (at_start and self.heading == 0 and self.front is not None
                        and self.front <= self.front_stop + 0.10)
        if inside_start:
            self.edges.discard(edge(START, FIRST_CELL))
            # atrás no hay sensor: arrancó adentro de una celda y el camino puede
            # seguir por detrás (si es afuera, _looks_outside lo hace volver)
            behind = edge(START, step(START, 2))
            if behind not in self.blocked and not self.reactive:   # reactivo: atrás = afuera
                self.edges.add(behind)
        self._inside_start = inside_start
        self._last_opened = []
        for rel in opened:
            n = self._neighbor(rel)
            if at_start and not inside_start and n != FIRST_CELL:
                continue                    # afuera del laberinto todo se ve abierto
            if inside_start:
                d = self.right if rel == 1 else self.left
                if d is None or d > self.outside_dist:
                    continue                # da al espacio abierto de afuera
            # reactivo: decide con lo que ven ahora los sensores; los cierres por
            # trabarse son del mapa (con la celda mal estimada, cerraban todo)
            self._last_opened.append(rel)
            if edge(self.cell_xy, n) in self.blocked:
                continue                    # ahí se trabó: el eco "abierto" era falso
            self.edges.add(edge(self.cell_xy, n))

        # flechas sin posición: se asignan a la próxima bifurcación o pared de frente
        # (en START no: afuera "todo se ve abierto" y la flecha vista desde la zona de
        # inicio es la de la primera bifurcación de adentro; si se guardara acá, se
        # perdería y en (0, 1) la cámara ya puede no verla)
        is_junction = len(opened) >= 2 or 0 not in opened
        if is_junction and self.pending and self.cell_xy != START:
            now = self._now()
            for color, (t, abs_dir) in self.pending.items():
                if now - t <= self.arrow_timeout:
                    self._store_arrow(self.cell_xy, color, abs_dir)
            self.pending.clear()
        return opened

    def _decide_explore(self):
        self.status = NavStatus.EXPLORING
        cell = self.cell_xy

        known = self.cube_cells.get(self.target)
        if known == cell:
            self.cube_cells.pop(self.target)        # estoy ahí y no lo veo: lo olvido
        elif known is not None:
            route = self._bfs(cell, lambda c: c == known)
            if route and len(route) > 1:
                self.detail = f'hacia el cubo {self.target} visto en {known}'
                return self._rel_to(route[1])

        abs_dir = self.arrows.get((cell, self.target))
        if abs_dir is not None and cell not in self.arrows_used:
            n = step(cell, abs_dir)
            if edge(cell, n) in self.edges:
                self.arrows_used.add(cell)
                self.detail = f'flecha {self.target}'
                return self._rel_to(n)
            self.get_logger().warn(f'La flecha {self.target} de {cell} apunta a una pared')

        # media vuelta al final: la celda sin visitar puede quedar atrás (p. ej. si el
        # robot giró hacia un paso que resultó pared). Sin esto, la celda actual es
        # frontera, el BFS da un camino de largo 1 y se cortaba con EXPLORED_ALL.
        for rel in self.preference + [2]:
            n = self._neighbor(rel)
            if edge(cell, n) in self.edges and n not in self.visited:
                self.detail = 'celda nueva'
                return rel

        route = self._bfs(cell, self._is_frontier)
        if route and len(route) > 1:
            self.detail = f'hacia la zona sin explorar {route[-1]}'
            return self._rel_to(route[1])

        if not any(cell in e for e in self.edges):
            return self._reanchor()

        if self._explore_pass < self.explore_passes:
            # Antes de rendirse, otra vuelta: una lectura falsa (pared que no está,
            # o un paso que pareció cerrado) deja partes del laberinto afuera del
            # mapa. Se olvida qué celdas se visitaron (los pasos conocidos quedan) y
            # se vuelve a pasar por todas, mirando de nuevo con los sensores.
            self._explore_pass += 1
            self.visited = {START, cell} | self.outside     # lo de afuera no se repite
            self.blocked = {e for e in self.blocked
                            if e[0] in self.outside or e[1] in self.outside}
            self.arrows_used = set()
            self.get_logger().warn(
                f'recorrí todo sin encontrar el cubo {self.target or "(ninguno)"}: '
                f'otra pasada ({self._explore_pass}/{self.explore_passes})')
            return self._decide_explore()

        self.mode = NavCommand.HOLD
        self.status = NavStatus.EXPLORED_ALL
        self.detail = f'recorrí todo sin encontrar el cubo {self.target}'
        return None

    def _reanchor(self):
        """
        Perdido: el mapa dice que la celda actual no tiene ninguna salida.

        Pasa si el robot no está donde cree (p. ej. cree estar en el INICIO, donde
        solo cuenta la entrada, y en realidad tiene una pared adelante): antes daba
        EXPLORED_ALL sin moverse y, con la misión insistiendo, se quedaba ahí para
        siempre. Se olvida el mapa, se toma esta celda como nueva (con coordenadas
        lejos de las viejas: deja de ser el INICIO y se miran los costados), se da
        por abierto el paso de atrás (por ahí llegó) y se sigue explorando.
        Volver al inicio ya no es posible con este mapa (NO_ROUTE).
        """
        self._reanchors += 1
        new = (0, 1000 * self._reanchors)
        back = step(new, self.heading + 2)
        self.cell_xy, self.offset = new, 0.0
        self.visited = {START, new}
        self.edges = {edge(new, back)}
        self.blocked, self.turn_fails, self.outside = set(), {}, set()
        self.arrows, self.arrow_votes, self.arrows_used = {}, {}, set()
        self.pending, self.cube_cells = {}, {}
        self._explore_pass = 1
        self.get_logger().warn('perdido: la celda no tiene salidas en el mapa; la tomo como '
                               'nueva, miro alrededor y sigo explorando desde acá')
        self._sense_cell()
        return self._decide_explore()

    def _decide_goto(self):
        cell, goal = self.cell_xy, self.goal
        if cell == goal:
            self.mode = NavCommand.HOLD
            self.status = NavStatus.AT_START if goal == START else NavStatus.AT_GOAL
            self.detail = 'en la zona de inicio' if goal == START else f'en la celda {goal}'
            return None
        route = self._bfs(cell, lambda c: c == goal)
        if not route:
            self.mode = NavCommand.HOLD
            self.status = NavStatus.NO_ROUTE
            self.detail = f'no conozco un camino a {goal}'
            return None
        self.status = NavStatus.RETURNING if goal == START else NavStatus.GOING
        self.detail = f'hacia {goal} ({len(route) - 1} celdas)'
        return self._rel_to(route[1])

    def _decide(self):
        if self.mode in (NavCommand.HOLD, NavCommand.APPROACH):
            self._start(Phase.HOLD)
            return
        if self._us_t is None or self._now() - self._us_t > self.us_fresh:
            # sin lecturas (la ESP32 todavía no publica, o se cortó): decidir así
            # daría "todo cerrado" y EXPLORED_ALL. Se espera en el lugar.
            if not self._waiting_us:
                self.get_logger().warn('Sin lecturas ultrasónicas: espero para decidir')
                self._waiting_us = True
            self._start(Phase.SETTLE)
            return
        self._waiting_us = False
        if (self.reactive and self.mode == NavCommand.EXPLORE
                and self.front is not None and self.front <= self.front_wall
                and self._now() - self._unknown_arrow_t <= 1.0
                and self._now() - self._phase_t0 < self.settle_time + self.arrow_wait):
            # frente a la pared se ve una flecha pero su sentido todavía no se
            # confirmó (en la pista se confirmaba medio segundo después de decidir)
            if self.detail != 'espero el sentido de la flecha':
                self.detail = 'espero el sentido de la flecha'
                self.get_logger().info(self.detail)
            return
        if (self.mode in (NavCommand.EXPLORE, NavCommand.RETURN, NavCommand.GOTO)
                and self.cell_xy != START and self._looks_outside()):
            self._leave_outside()
            return
        opened = self._sense_cell()
        self._execute(self._choose(), opened)

    def _looks_outside(self):
        """
        Los dos laterales sin pared en outside_dist: afuera del laberinto.

        Al salir por la entrada, a los dos costados queda el espacio abierto. Adentro
        eso pide un cruce con pasillos largos hacia los dos lados (en el 8x8 de
        prueba, con "2 de 3" incluyendo el frontal, había falsos positivos).
        """
        # con la mediana de las últimas lecturas: en la pista un lateral dio LIBRE y el
        # otro 2 m adentro del laberinto (eco perdido) y daba media vuelta creyendo que
        # había salido. (Exigir 1 s seguido no servía: afuera, un lateral que a veces
        # toca la pared exterior reiniciaba la cuenta y no se daba cuenta de que salió.)
        left, right = self._us_median(1), self._us_median(2)
        return all(d is not None and d > self.outside_dist for d in (left, right))

    def _leave_outside(self):
        """Salió del laberinto: esta celda queda marcada como afuera y vuelve por donde vino."""
        cell = self.cell_xy
        back = step(cell, self.heading + 2)
        self.outside.add(cell)
        self.visited.add(cell)
        for h in range(4):
            n = step(cell, h)
            if n != back:
                self.edges.discard(edge(cell, n))
                self.blocked.add(edge(cell, n))
        self.edges.add(edge(cell, back))
        self.detail = 'afuera del laberinto: vuelvo'
        self.get_logger().warn(f'celda {cell}: {self.detail}')
        self._execute(2, [])

    def _choose(self):
        if self.mode == NavCommand.EXPLORE:
            return self._decide_reactive() if self.reactive else self._decide_explore()
        return self._decide_goto()

    def _decide_reactive(self):
        """
        Decisión reactiva en un cruce, por prioridad, con lo que ven los sensores ahora.

            1. el cubo buscado a la vista, de costado: doblar hacia él (si está
               adelante, TARGET_FOUND ya frenó el avance)
            2. la última flecha del color buscado (vista a menos de arrows.max_dist,
               hace menos de arrows.timeout): doblar hacia donde apunta
            3. regla de la mano (derecha por defecto): el primer paso abierto
               empezando por ese lado; sin ninguno, media vuelta

        No depende de saber en qué celda está: un error de distancia ya no lo pierde.
        Isla: con la regla de la mano, si la pared de ese lado es una isla, da vueltas
        alrededor para siempre. Si vuelve a decidir en la misma celda con el mismo
        rumbo sin haber seguido una flecha en el medio, está dando vueltas: cambia de
        mano. (La celda sale de la odometría: si está corrida, a lo sumo cambia de
        mano de más, que no lo traba.)
        """
        self.status = NavStatus.EXPLORING
        opened = [r for r in self._last_opened if r not in self._avoid_next]
        self._avoid_next = set()
        junction = len(opened) >= 2 or 0 not in opened
        now = self._now()

        det = self.cubes.get(self.target)
        if det is not None and now - det[0] <= 1.0 and det[1] < 1.2:
            side = -1 if det[2] > 0.2 else (1 if det[2] < -0.2 else 0)   # y > 0: izquierda
            if side and side in opened:
                self.loop_seen.clear()
                self.detail = f'hacia el cubo {self.target}'
                return side

        for c in [c for c, v in self.react_arrows.items() if now - v[0] > self.arrow_timeout]:
            self.react_arrows.pop(c)
        # Sin color fijado todavía (la misión lo fija con la primera flecha): se sigue
        # la última flecha vista de cualquier color, la misma que va a elegir la misión.
        # Antes se ignoraban todas y en el primer cruce doblaba por la regla de la mano.
        color = self.target
        if not color and self.react_arrows:
            color = max(self.react_arrows, key=lambda c: self.react_arrows[c][0])
        a = self.react_arrows.get(color) if color else None
        wall_ahead = 0 not in opened
        if a is not None and not wall_ahead:
            # La flecha está en la pared del fondo (se pone en la pared que el robot
            # tiene enfrente al llegar al cruce): seguir derecho hasta esa pared aunque
            # pase por aberturas laterales; recién ahí doblar. Antes doblaba en el
            # primer cruce después de verla.
            ahead = a[2] is None or abs(a[2]) <= self.arrow_ahead_y
            if ahead:
                self.detail = f'sigo hasta la pared de la flecha {color}'
                return 0
        if a is not None and wall_ahead:
            rel = {0: 0, 1: 1, 2: 2, 3: -1}[(a[1] - self.heading) % 4]
            if rel in opened or rel == 2:
                self.react_arrows.pop(color, None)
                self.loop_seen.clear()
                self.detail = f'flecha {color}'
                return rel
            self.get_logger().warn(f'la flecha {color} apunta a una pared: la ignoro')
            self.react_arrows.pop(color, None)

        key = (self.cell_xy, self.heading)
        if junction and key in self.loop_seen:
            self.hand_now = 'left' if self.hand_now == 'right' else 'right'
            self.loop_seen.clear()
            self.get_logger().warn(
                f'vuelvo a {self.cell_xy} con el mismo rumbo sin flechas: estoy dando '
                f'vueltas (isla); cambio a la mano '
                f'{"derecha" if self.hand_now == "right" else "izquierda"}')
        if junction:
            self.loop_seen.add(key)
        return self._hand_choice(opened)

    def _hand_choice(self, opened):
        if self.straight_first:
            order = [0, 1, -1] if self.hand_now == 'right' else [0, -1, 1]
        else:
            order = [1, 0, -1] if self.hand_now == 'right' else [-1, 0, 1]
        rel = next((r for r in order if r in opened), 2)
        mano = 'derecha' if self.hand_now == 'right' else 'izquierda'
        if rel == 2:
            self.detail = 'sin salida: media vuelta'
        elif rel == 0 and self.straight_first:
            self.detail = 'sigo derecho'
        else:
            self.detail = f'mano {mano}'
        return rel

    def _execute(self, rel, opened):
        if rel is None:
            self.get_logger().info(f'Detenido: {self.detail}')
            self._start(Phase.HOLD)
            return

        # opened es lo que ven los sensores; _last_opened, lo que se usó para decidir
        # (sin los pasos bloqueados ni los de afuera). Si difieren se muestran los dos:
        # "abiertos [0]: media vuelta" sin más parecía un giro sin razón.
        usable = '' if list(opened) == self._last_opened else f' (usables {self._last_opened})'
        self.get_logger().info(
            f'celda {self.cell_xy} rumbo {self.heading} abiertos {opened}{usable}: '
            f'{REL_NAME[rel]} ({self.detail})')
        if rel == 0:
            self.offset = 0.0
            self._front_prev = None
            self._side_prev = [None, None]
            self._start(Phase.MOVE)
        else:
            self._begin_turn(rel)

    # ---------- salidas ----------
    def _pose(self):
        """Pose estimada: centro de la celda + avance + giro en curso (interpolado)."""
        dx, dy = DXY[self.heading]
        x = self.cell_xy[0] * self.cell + self.offset * dx
        y = self.cell_xy[1] * self.cell + self.offset * dy
        yaw = heading_to_yaw(self.heading)
        if self._imu_ok() and self.yaw_target is not None:
            return x, y, yaw + (self._yaw_now() - self.yaw_target)   # incluye el giro en curso
        if self.phase == Phase.TURN:
            total = self._turn_total()
            frac = min(1.0, self._turn_progress / total) if total > 0 else 0.0
            if self._turn_rel == 2:
                yaw += math.pi * frac                       # media vuelta a la izquierda
            else:
                yaw -= self._turn_rel * (math.pi / 2.0) * frac
        return x, y, yaw

    def _publish_tf(self):
        if self.tf_pub is None:
            return
        x, y, yaw = self._pose()
        tf = TransformStamped()
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.header.frame_id = self.map_frame
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.rotation.z = math.sin(yaw / 2.0)
        tf.transform.rotation.w = math.cos(yaw / 2.0)
        self.tf_pub.sendTransform(tf)

    def _publish_map(self):
        if self.map_pub.get_subscription_count() == 0:
            return
        x, y, yaw = self._pose()
        data = {
            'cell': list(self.cell_xy), 'heading': self.heading, 'cell_size': self.cell,
            'pose': [x, y, yaw], 'phase': self.phase.name, 'mode': int(self.mode),
            'target': self.target, 'pass': self._explore_pass,
            'visited': [list(c) for c in self.visited],
            'edges': [[list(a), list(b)] for a, b in self.edges],
            'blocked': [[list(a), list(b)] for a, b in self.blocked],
            'arrows': [[list(c), col, d] for (c, col), d in self.arrows.items()],
            'cubes': {col: list(c) for col, c in self.cube_cells.items()},
        }
        self.map_pub.publish(String(data=json.dumps(data)))

    def _publish_status(self):
        s = NavStatus()
        s.header.stamp = self.get_clock().now().to_msg()
        s.state = self.status
        s.detail = self.detail
        s.target_color = self.target
        s.cell_x, s.cell_y = self.cell_xy
        s.heading = self.heading
        s.cells_visited = len(self.visited)
        self.status_pub.publish(s)


def main(args=None):
    rclpy.init(args=args)
    node = NavigationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
