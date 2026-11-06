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
import math

from caid_interfaces.msg import (ArrowDetection, ArrowDetectionArray, CubeDetection,
                                 NavCommand, NavStatus)
from geometry_msgs.msg import TransformStamped, Twist
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32MultiArray, Int32MultiArray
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
        self.odom_mode = str(self._p('odometry', 'ticks'))            # ticks | time

        self.cell = float(self._p('maze.cell_length', 0.32))
        self.side_wall = float(self._p('maze.side_wall_max', 0.20))
        self.front_wall = float(self._p('maze.front_wall_max', 0.22))
        self.front_stop = float(self._p('maze.front_stop', 0.07))
        self.side_target = float(self._p('maze.side_target', 0.06))

        wheel_d = float(self._p('robot.wheel_diameter', 0.065))
        ppr = int(self._p('robot.encoder_ppr', 20))
        self.m_per_tick = math.pi * wheel_d / ppr

        self.v_cruise = float(self._p('speed.linear', 0.15))
        self.w_turn = float(self._p('speed.turn', 1.2))
        self.v_backup = float(self._p('speed.backup', 0.08))

        self.kp = float(self._p('centering.kp', 4.0))
        self.kd = float(self._p('centering.kd', 0.3))
        self.dead = float(self._p('centering.dead_zone', 0.01))
        self.w_max = float(self._p('centering.max_angular', 1.0))

        self.turn_mode = str(self._p('turn.mode', 'ticks'))            # ticks | time
        self.ticks_90 = int(self._p('turn.ticks_90', 6))
        self.time_90 = float(self._p('turn.time_90', 1.3))

        self.settle_time = float(self._p('decision.settle_time', 0.4))
        self.us_fresh = float(self._p('decision.us_fresh', 0.5))   # s de antigüedad máxima
        self.preference = [REL[s] for s in
                           self._p('decision.preference', ['straight', 'right', 'left'])]

        self.arrow_timeout = float(self._p('arrows.timeout', 4.0))
        self.arrow_min_conf = float(self._p('arrows.min_confidence', 0.6))
        self.arrow_min_votes = int(self._p('arrows.min_votes', 2))
        self.arrow_turn_guard = float(self._p('arrows.turn_guard', 0.15))   # s tras un giro

        self.grasp_x = float(self._p('approach.grasp_distance', 0.15))
        self.app_tol = float(self._p('approach.tolerance', 0.01))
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
        self._us_t = None                               # última lectura ultrasónica
        self._waiting_us = False
        self.w_center = 0.0
        self._prev_e = None
        self._prev_t = 0.0
        self.ticks = None                               # (izq, der) pulsos acumulados
        self._last_ticks = None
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
        self._v_cmd = 0.0

        # ---------- ROS ----------
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(NavStatus, '/navigation/status', 10)
        self.tf_pub = TransformBroadcaster(self) if self.publish_tf else None
        # La ESP32 publica en best effort: un suscriptor RELIABLE no la recibe.
        # sensor_data (best effort) acepta publicadores best effort y reliable.
        self.create_subscription(Float32MultiArray, '/ultrasonic', self._on_us,
                                 qos_profile_sensor_data)
        self.create_subscription(Int32MultiArray, '/wheel_ticks', self._on_ticks,
                                 qos_profile_sensor_data)
        self.create_subscription(ArrowDetectionArray, '/perception/arrows', self._on_arrows, 10)
        self.create_subscription(CubeDetection, '/perception/cube', self._on_cube, 10)
        self.create_subscription(NavCommand, '/navigation/command', self._on_cmd, 10)
        self.create_timer(1.0 / self.rate, self._loop)
        self.create_timer(0.1, self._publish_status)

        self.get_logger().info(
            f'navigation_node listo (celda {self.cell} m, odometría {self.odom_mode}, '
            f'giros por {self.turn_mode})')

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

    def _reset_map(self):
        self._reset_pose()
        self.visited = {START}
        self.edges = set()          # pasos abiertos entre celdas vecinas
        self.arrows = {}            # (celda, color) -> rumbo absoluto
        self.arrow_votes = {}       # (celda, color) -> votos por rumbo [N, E, S, O]
        self.arrows_used = set()    # celdas cuya flecha ya se siguió en este EXPLORE
        self.pending = {}           # color -> (t, rumbo absoluto): flechas sin posición
        self.cube_cells = {}        # color -> celda donde se vio ese cubo

    def _start(self, phase):
        self.phase = phase
        self._phase_t0 = self._now()
        self._turn_progress = 0.0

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
        det = self.cubes.get(self.target)
        return det is not None and self._now() - det[0] <= self.app_fresh

    # ================= callbacks =================
    def _on_us(self, msg):
        if len(msg.data) < 3:
            return
        self.front, self.left, self.right = [d if d >= 0.0 else None for d in msg.data[:3]]
        self._us_t = self._now()
        self._update_centering()

    def _update_centering(self):
        l, r = self.left, self.right
        lw = l is not None and l < self.side_wall
        rw = r is not None and r < self.side_wall
        if lw and rw:
            e = (l - r) / 2.0               # > 0: más cerca de la derecha -> girar a la izquierda
        elif lw:
            e = l - self.side_target
        elif rw:
            e = self.side_target - r
        else:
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
            if rel is None or not color or a.confidence < self.arrow_min_conf:
                continue
            abs_dir = (self.heading + rel) % 4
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
        mag = dticks * self.m_per_tick if self.odom_mode == 'ticks' else abs(self._v_cmd) * dt
        return math.copysign(mag, self._v_cmd) if self._v_cmd != 0.0 else 0.0

    def _loop(self):
        t = self._now()
        dt = t - self._last_loop_t
        self._last_loop_t = t
        dticks = self._tick_delta()

        # EXPLORE termina sola al ver el cubo buscado
        if (self.mode == NavCommand.EXPLORE and self.phase in (Phase.MOVE, Phase.SETTLE)
                and self._target_seen()):
            self.mode = NavCommand.HOLD
            self.status = NavStatus.TARGET_FOUND
            self.detail = f'veo el cubo {self.target}'
            self.get_logger().info(self.detail)
            self._start(Phase.HOLD)

        tw = Twist()
        if self.phase == Phase.MOVE:
            tw = self._step_move(dt, dticks)
        elif self.phase == Phase.TURN:
            tw = self._step_turn(dt, dticks)
        elif self.phase == Phase.APPROACH:
            tw = self._step_approach(dt, dticks)
        elif self.phase == Phase.BACKUP:
            tw = self._step_backup(dt, dticks)
        elif self.phase == Phase.SETTLE and t - self._phase_t0 >= self.settle_time:
            self._decide()

        self._v_cmd = tw.linear.x
        self.cmd_pub.publish(tw)        # siempre, incluso ceros: watchdog de la ESP32
        self._publish_tf()

    # ---------- primitivas de movimiento ----------
    def _step_move(self, dt, dticks):
        self.offset += self._dist_step(dt, dticks)
        f = self.front
        if f is not None and f <= self.front_stop:
            return self._arrive(by_wall=True)
        if self.offset >= self.cell:
            return self._arrive(by_wall=False)

        v = self.v_cruise
        if f is not None:
            v = min(v, max(0.05, 1.5 * (f - self.front_stop)))   # frena al acercarse a una pared
        tw = Twist()
        tw.linear.x = v
        tw.angular.z = self.w_center
        return tw

    def _arrive(self, by_wall):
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
                self.get_logger().warn(
                    f'Pared entre {self.cell_xy} y {ahead}: la saco del mapa')
        self.offset = 0.0
        self._start(Phase.SETTLE)
        return Twist()

    def _turn_total(self):
        n = 2 if self._turn_rel == 2 else 1
        return (self.ticks_90 if self.turn_mode == 'ticks' else self.time_90) * n

    def _step_turn(self, dt, dticks):
        self._turn_progress += dticks if self.turn_mode == 'ticks' else dt
        done = self._turn_progress >= self._turn_total()

        n = 2 if self._turn_rel == 2 else 1
        if not done and self._now() - self._phase_t0 > 3.0 * self.time_90 * n:
            self.get_logger().warn('Giro terminado por timeout (¿llegan los /wheel_ticks?)')
            done = True

        if done:
            self._turn_end_t = self._now()
            self.heading = (self.heading + self._turn_rel) % 4
            self.pending.clear()
            self._prev_e = None
            self.offset = 0.0
            self._start(Phase.MOVE)
            return Twist()

        tw = Twist()
        tw.angular.z = self.w_turn if self._turn_rel in (-1, 2) else -self.w_turn
        return tw

    def _step_backup(self, dt, dticks):
        before = self.offset
        self.offset += self._dist_step(dt, dticks)
        crossed = before != 0.0 and (before > 0.0) != (self.offset > 0.0)
        if abs(self.offset) <= self.app_tol or crossed:
            self.offset = 0.0
            self._start(Phase.SETTLE)
            return Twist()
        tw = Twist()
        tw.linear.x = -self.v_backup if self.offset > 0.0 else self.v_backup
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
        if abs(e) <= self.app_tol:
            self.mode = NavCommand.HOLD
            self.status = NavStatus.APPROACH_DONE
            self.detail = f'cubo {self.target} a distancia de agarre'
            self.get_logger().info(self.detail)
            self._start(Phase.HOLD)
            return Twist()

        v = max(-self.app_vmax, min(self.app_vmax, self.app_kp * e))
        if v > 0.0 and self.front is not None and self.front <= self.front_stop:
            v = 0.0
        tw = Twist()
        tw.linear.x = v
        tw.angular.z = self.w_center    # la base del brazo compensa el corrimiento lateral
        return tw

    # ---------- decisión ----------
    def _sense_cell(self):
        """Registra los pasos abiertos que ven los sensores. Devuelve los rel abiertos."""
        opened = []
        if self.front is not None and self.front > self.front_wall:
            opened.append(0)
        if self.right is not None and self.right > self.side_wall:
            opened.append(1)
        if self.left is not None and self.left > self.side_wall:
            opened.append(-1)

        for rel in opened:
            n = self._neighbor(rel)
            if self.cell_xy == START and n != FIRST_CELL:
                continue                    # afuera del laberinto todo se ve abierto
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

        self.mode = NavCommand.HOLD
        self.status = NavStatus.EXPLORED_ALL
        self.detail = f'recorrí todo sin encontrar el cubo {self.target}'
        return None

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
        opened = self._sense_cell()
        rel = self._decide_explore() if self.mode == NavCommand.EXPLORE else self._decide_goto()

        if rel is None:
            self.get_logger().info(f'Detenido: {self.detail}')
            self._start(Phase.HOLD)
            return

        self.get_logger().info(
            f'celda {self.cell_xy} rumbo {self.heading} abiertos {opened}: '
            f'{REL_NAME[rel]} ({self.detail})')
        if rel == 0:
            self.offset = 0.0
            self._start(Phase.MOVE)
        else:
            self._turn_rel = rel
            self._start(Phase.TURN)

    # ---------- salidas ----------
    def _pose(self):
        """Pose estimada: centro de la celda + avance + giro en curso (interpolado)."""
        dx, dy = DXY[self.heading]
        x = self.cell_xy[0] * self.cell + self.offset * dx
        y = self.cell_xy[1] * self.cell + self.offset * dy
        yaw = heading_to_yaw(self.heading)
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
