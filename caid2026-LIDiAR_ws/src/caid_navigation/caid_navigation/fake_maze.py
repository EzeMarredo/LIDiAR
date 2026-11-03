#!/usr/bin/env python3
"""
Laberinto falso para probar navigation_node sin robot.

Lee /navigation/status (celda y rumbo) y publica:
  - lo que verian los sensores: /fake_us, /perception/arrows, /perception/cube
  - el laberinto para RViz: /fake_maze/markers
La pose del robot (TF map -> base_footprint) la publica navigation_node.

Laberinto (rumbo 0 = +y, hacia adentro):

  y
  5   [-2,5]--[-1,5]G--[0,5]    [1,5]--[2,5]
        |                |        |       |
  4   [-2,4]           [0,4]----[1,4]   [2,4]R
        |                          |
  3   [-2,3]--[-1,3]---[0,3]----[1,3]--[2,3]
                |        |                |
  2   [-2,2]--[-1,2]   [0,2]            [2,2]
        |                |                |
  1   [-2,1]           [0,1]            [2,1]B
                         |
  0                    [0,0]  inicio
       x=-2     -1       0        1       2

Cubos: R rojo, G verde, B azul. Hay un bucle por arriba.
Flechas en las bifurcaciones (0,3), (1,3), (1,4) y (-1,3).

Con el parámetro 'world' carga en cambio un laberinto de Gazebo generado por
caid_04_a_world.py (paredes, islas, cubos, flechas en pared) y decide qué
flechas "ve" con un modelo de la cámara real: campo visual, alcance, ángulo de
incidencia sobre la pared y línea de visión (ver maze_world.py). Así se prueba
la lógica completa sobre los laberintos del equipo, con flechas que el robot de
verdad podría leer.

Flechas: con arrows.layout = frente (por defecto) se recolocan como dice el
reglamento (place_arrows_front); con world se usan las del .world. Con
arrows.position cada flecha sale con su posición en base_link, como la
publica percepción midiéndola por el tamaño de la punta; para eso se usa la
pose que navigation_node publica por TF (map -> base_footprint), así la
posición es relativa a donde está el robot y no al centro de la celda.

Fallas inyectables (parámetros fault.*, probabilidades 0-1; semilla fault.seed):
    arrow_drop   cada flecha visible falta en un cuadro (oclusión, desenfoque)
    arrow_blind  fracción de flechas que no se detectan nunca (mal iluminada,
                 despintada): se sortea una vez al cargar el laberinto
    arrow_flip   una flecha sale con otro sentido en un cuadro (lectura errónea
                 que pasó el filtro temporal de percepción)
    cube_drop    el cubo falta en un cuadro
    us_glitch    un ultrasónico frente a una pared lee "libre" (eco perdido,
                 típico del HC-SR04)
    range_sigma  error relativo (desvío estándar) de la distancia a la flecha
El ultrasónico de adelante baja a medida que el robot avanza hacia una pared
(con la pose de TF): si navegación cree que hay paso donde hay pared, frena
contra ella como frenaría el robot real.

Uso:
    ros2 launch caid_bringup sim.launch.xml
    ros2 launch caid_bringup sim_mission.launch.xml world:=<ruta>/caid_laberinto_2.world
"""

import math
import random

from caid_interfaces.msg import ArrowDetection, ArrowDetectionArray, CubeDetection, NavStatus
from caid_navigation.maze_world import CameraModel, load_world, Maze, place_arrows_front
from geometry_msgs.msg import Point
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import ColorRGBA, Float32MultiArray
import tf2_ros
from visualization_msgs.msg import Marker, MarkerArray

DXY = ((0, 1), (1, 0), (0, -1), (-1, 0))     # rumbo 0 = norte (+y), 1 = este (+x)
START = (0, 0)
N, E, S, W = 0, 1, 2, 3

# ---------- definicion del laberinto (editar para probar otros) ----------
PASSAGES = [
    ((0, 0), (0, 1)), ((0, 1), (0, 2)), ((0, 2), (0, 3)),
    ((-1, 3), (0, 3)), ((0, 3), (1, 3)), ((1, 3), (2, 3)), ((-2, 3), (-1, 3)),
    ((-1, 3), (-1, 2)), ((-2, 2), (-1, 2)), ((-2, 2), (-2, 1)),
    ((2, 3), (2, 2)), ((2, 2), (2, 1)),
    ((1, 3), (1, 4)), ((0, 4), (1, 4)), ((1, 4), (1, 5)), ((1, 5), (2, 5)), ((2, 5), (2, 4)),
    ((-2, 3), (-2, 4)), ((-2, 4), (-2, 5)), ((-2, 5), (-1, 5)), ((-1, 5), (0, 5)),
    ((0, 5), (0, 4)),
]
ARROWS = {                                    # (celda de la bifurcacion, color) -> rumbo absoluto
    ((0, 3), 'red'): E, ((0, 3), 'blue'): E, ((0, 3), 'green'): W,
    ((1, 3), 'red'): N, ((1, 3), 'blue'): E,
    ((1, 4), 'red'): N,
    ((-1, 3), 'green'): W,
}
CUBES = {(2, 4): 'red', (-1, 5): 'green', (2, 1): 'blue'}

CELL = 0.32                                   # largo de celda [m] (igual a maze.cell_length)
OPEN, WALL_FRONT, WALL_SIDE = 0.60, 0.10, 0.06
ROBOT_US_SPAN = 0.20                          # m entre ultrasónicos laterales (aprox.)
REL_TO_ARROW = {0: ArrowDetection.FORWARD, 1: ArrowDetection.RIGHT,
                2: ArrowDetection.BACK, 3: ArrowDetection.LEFT}

COLORS = {
    'red': (0.9, 0.1, 0.1, 1.0),
    'green': (0.1, 0.8, 0.2, 1.0),
    'blue': (0.1, 0.3, 0.9, 1.0),
    'floor': (0.75, 0.75, 0.75, 1.0),
    'start': (0.3, 0.8, 0.3, 0.6),
    'visited': (0.4, 0.7, 1.0, 0.6),
    'wall': (0.25, 0.25, 0.3, 1.0),
    'island': (0.35, 0.35, 0.4, 1.0),
}


def is_open(a, b):
    return (a, b) in PASSAGES or (b, a) in PASSAGES


def step(c, h):
    dx, dy = DXY[h % 4]
    return (c[0] + dx, c[1] + dy)


def maze_cells():
    cells = set()
    for a, b in PASSAGES:
        cells.update((a, b))
    return cells


def heading_to_yaw(h):
    return math.pi / 2.0 - h * math.pi / 2.0      # rumbo 0 = +y


def color(name):
    r, g, b, a = COLORS[name]
    return ColorRGBA(r=r, g=g, b=b, a=a)


class FakeMaze(Node):

    def __init__(self):
        super().__init__('fake_maze')
        self.cell, self.heading = START, 0
        self.visited = {START}

        world = str(self.declare_parameter('world', '').value)
        # celda con la que navigation_node publica la pose (maze.cell_length): el
        # dibujo se escala a esa medida para que el robot quede sobre su celda en RViz
        self.disp = self._float('display_cell', CELL)
        # pared lateral con el robot centrado: (pasillo libre - ancho entre sensores) / 2
        self.side = max(0.03, (self.disp - 0.02 - ROBOT_US_SPAN) / 2.0)
        self.cam = CameraModel(
            hfov_deg=self._float('camera.hfov_deg', 46.0),
            max_range=self._float('camera.max_range', 0.9),
            max_incidence_deg=self._float('camera.max_incidence_deg', 40.0))
        self.markers_on = bool(self.declare_parameter('markers', True).value)
        layout = str(self.declare_parameter('arrows.layout', 'frente').value)
        self.arrow_pos = bool(self.declare_parameter('arrows.position', True).value)
        self.f_drop = self._float('fault.arrow_drop', 0.0)
        f_blind = self._float('fault.arrow_blind', 0.0)
        self.f_flip = self._float('fault.arrow_flip', 0.0)
        self.f_cube = self._float('fault.cube_drop', 0.0)
        self.f_us = self._float('fault.us_glitch', 0.0)
        self.f_range = self._float('fault.range_sigma', 0.05)
        self.rng = random.Random(int(self.declare_parameter('fault.seed', 1).value))
        self.blind = set()
        self.maze: Maze = None
        if world:
            self.maze = load_world(world)
            self.maze.cache_visibility = True
            if layout == 'frente':
                for note in place_arrows_front(self.maze):
                    self.get_logger().warn(note)
            self.blind = {a.name for a in self.maze.arrows if self.rng.random() < f_blind}
            mounts = [a.mount for a in self.maze.arrows]
            self.get_logger().info(
                f'laberinto {self.maze.name}: {len(self.maze.cells) - 1} celdas, paso '
                f'{self.maze.pitch:.3f} m, {len(self.maze.arrows)} flechas ({layout}: '
                f'{mounts.count("frente")} de frente, {mounts.count("lateral")} laterales), '
                f'cubos {sorted(self.maze.cubes.values())}. Cámara: FOV '
                f'{self.cam.hfov_deg:.0f} grados, {self.cam.max_range} m, incidencia <= '
                f'{self.cam.max_incidence_deg:.0f} grados')
        if any((self.f_drop, f_blind, self.f_flip, self.f_cube, self.f_us)):
            self.get_logger().info(
                f'fallas: drop {self.f_drop}, blind {f_blind} ({len(self.blind)} flechas), '
                f'flip {self.f_flip}, cubo {self.f_cube}, us {self.f_us}, '
                f'distancia {self.f_range}')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.us_pub = self.create_publisher(Float32MultiArray, '/fake_us', 10)
        self.arrow_pub = self.create_publisher(ArrowDetectionArray, '/perception/arrows', 10)
        self.cube_pub = self.create_publisher(CubeDetection, '/perception/cube', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/fake_maze/markers', 10)
        self.create_subscription(NavStatus, '/navigation/status', self.on_status, 10)

        self.create_timer(0.1, self.publish_sensors)
        self.create_timer(0.5, self.publish_markers)
        self.get_logger().info('Laberinto falso listo')

    def _float(self, name, default):
        # dynamic_typing: acepta 40 y 40.0 (desde la línea de comandos llega como entero)
        desc = ParameterDescriptor(dynamic_typing=True)
        return float(self.declare_parameter(name, default, desc).value)

    # ---------- el laberinto activo: el de Gazebo o el de este archivo ----------
    def _open(self, a, b):
        return self.maze.is_open(a, b) if self.maze else is_open(a, b)

    def _cubes(self):
        return self.maze.cubes if self.maze else CUBES

    def on_status(self, msg):
        self.cell, self.heading = (msg.cell_x, msg.cell_y), msg.heading
        if msg.cells_visited <= 1:              # se reinicio el mapa
            self.visited = {START}
        self.visited.add(self.cell)

    # ---------- pose real del robot ----------
    def _pose(self):
        """(x, y, yaw) en metros del laberinto según la TF de navigation_node, o None."""
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except tf2_ros.TransformException:
            return None
        k = (self.maze.pitch if self.maze else CELL) / self.disp
        q = tf.transform.rotation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        return tf.transform.translation.x * k, tf.transform.translation.y * k, yaw

    def _advance(self, pose, c, h):
        """Cuánto avanzó el robot desde el centro de su celda, en su rumbo [m]."""
        if pose is None:
            return 0.0
        P = self.maze.pitch if self.maze else CELL
        dx, dy = DXY[h % 4]
        return max(0.0, (pose[0] - c[0] * P) * dx + (pose[1] - c[1] * P) * dy)

    def _glitch(self, value, is_wall):
        return OPEN if is_wall and self.f_us > 0.0 and self.rng.random() < self.f_us else value

    # ---------- sensores falsos ----------
    def publish_sensors(self):
        c, h = self.cell, self.heading
        stamp = self.get_clock().now().to_msg()
        pose = self._pose()

        # ultrasonicos [frente, izq, der]; el de adelante baja al acercarse a la pared
        f_wall = not self._open(c, step(c, h))
        front = max(0.02, WALL_FRONT - self._advance(pose, c, h)) if f_wall else OPEN
        right = OPEN if self._open(c, step(c, h + 1)) else self.side
        left = OPEN if self._open(c, step(c, h + 3)) else self.side
        if c == START:                           # afuera del laberinto
            left = right = OPEN
        front = self._glitch(front, f_wall)
        right = self._glitch(right, right != OPEN)
        left = self._glitch(left, left != OPEN)
        self.us_pub.publish(Float32MultiArray(data=[front, left, right]))

        arr = ArrowDetectionArray()
        arr.header.stamp = stamp
        arr.header.frame_id = 'base_link'
        turning = pose is not None and abs(math.remainder(
            pose[2] - heading_to_yaw(h), 2.0 * math.pi)) > math.radians(10.0)
        if self.maze and not turning:
            # flechas en pared que la cámara real podría leer desde esta pose (a
            # mitad de un giro no: el modelo de visibilidad supone el rumbo de la celda)
            for a in self.maze.visible_arrows(c, h, self.cam):
                if a.points is None or a.name in self.blind:
                    continue
                if self.f_drop > 0.0 and self.rng.random() < self.f_drop:
                    continue
                points = a.points
                if self.f_flip > 0.0 and self.rng.random() < self.f_flip:
                    points = (points + self.rng.choice((1, 2, 3))) % 4
                det = ArrowDetection(direction=REL_TO_ARROW[(points - h) % 4], color=a.color,
                                     segments=a.length_class, confidence=0.9,
                                     position_valid=False)
                if self.arrow_pos and pose is not None:
                    # base_link: x adelante, y a la izquierda
                    vx, vy = a.pos[0] - pose[0], a.pos[1] - pose[1]
                    cy, sy = math.cos(pose[2]), math.sin(pose[2])
                    gain = 1.0 + self.rng.gauss(0.0, self.f_range) if self.f_range > 0 else 1.0
                    det.position_valid = True
                    det.position.x = gain * (cy * vx + sy * vy)
                    det.position.y = gain * (-sy * vx + cy * vy)
                    det.position.z = 0.08
                arr.arrows.append(det)
        else:
            # flechas: solo mientras el robot se acerca a la bifurcacion
            for (cell, col), abs_dir in ARROWS.items():
                if step(c, h) == cell:
                    arr.arrows.append(ArrowDetection(
                        direction=REL_TO_ARROW[(abs_dir - h) % 4], color=col,
                        segments=1, confidence=0.9, position_valid=False))
        if arr.arrows:
            self.arrow_pub.publish(arr)

        # cubo: a distancia de agarre cuando el robot esta en su celda
        col = self._cubes().get(c)
        if col and not (self.f_cube > 0.0 and self.rng.random() < self.f_cube):
            cube = CubeDetection(found=True, color=col, position_valid=True, confidence=0.9)
            cube.header.stamp = stamp
            cube.header.frame_id = 'base_link'
            cube.position.x = 0.15
            self.cube_pub.publish(cube)

    # ---------- RViz ----------
    def _marker(self, ns, mid, mtype, x, y, z, sx, sy, sz, col, yaw=0.0):
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.position = Point(x=x, y=y, z=z)
        m.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.orientation.w = math.cos(yaw / 2.0)
        m.scale.x, m.scale.y, m.scale.z = sx, sy, sz
        m.color = col
        return m

    def publish_markers(self):
        if not self.markers_on:
            return
        if self.maze:
            self.marker_pub.publish(self._world_markers())
            return
        ma = MarkerArray()
        mid = 0

        for c in sorted(maze_cells()):
            cx, cy = c[0] * self.disp, c[1] * self.disp

            name = 'start' if c == START else ('visited' if c in self.visited else 'floor')
            ma.markers.append(self._marker('floor', mid, Marker.CUBE, cx, cy, -0.003,
                                           self.disp * 0.97, self.disp * 0.97, 0.004, color(name)))
            mid += 1

            if c == START:                       # el inicio esta afuera: sin paredes
                continue
            for h in range(4):
                if is_open(c, step(c, h)):
                    continue
                dx, dy = DXY[h]
                wx, wy = cx + dx * self.disp / 2.0, cy + dy * self.disp / 2.0
                sx, sy = (self.disp, 0.01) if dy != 0 else (0.01, self.disp)
                ma.markers.append(self._marker('walls', mid, Marker.CUBE, wx, wy, 0.10,
                                               sx, sy, 0.20, color('wall')))
                mid += 1

        # flechas: varias en la misma celda se dibujan a distinta altura
        per_cell = {}
        for (c, col), abs_dir in ARROWS.items():
            k = per_cell.get(c, 0)
            per_cell[c] = k + 1
            ma.markers.append(self._marker('arrows', mid, Marker.ARROW,
                                           c[0] * self.disp, c[1] * self.disp, 0.12 + 0.05 * k,
                                           0.14, 0.03, 0.03, color(col),
                                           yaw=heading_to_yaw(abs_dir)))
            mid += 1

        # cubos: en una esquina de la celda para que el robot no los tape (dibujados de 30 mm)
        for c, col in CUBES.items():
            ma.markers.append(self._marker('cubes', mid, Marker.CUBE,
                                           c[0] * self.disp + 0.10, c[1] * self.disp + 0.10,
                                           0.015, 0.03, 0.03, 0.03, color(col)))
            mid += 1

        self.marker_pub.publish(ma)

    def _world_markers(self):
        mz = self.maze
        k = self.disp / mz.pitch                 # metros del .world -> metros de RViz
        P = self.disp
        ma = MarkerArray()
        mid = 0
        for c in sorted(mz.cells):
            name = 'start' if c == START else ('visited' if c in self.visited else 'floor')
            ma.markers.append(self._marker('floor', mid, Marker.CUBE, c[0] * P, c[1] * P,
                                           -0.003, P * 0.97, P * 0.97, 0.004, color(name)))
            mid += 1
        for c in sorted(mz.solid):
            ma.markers.append(self._marker('islands', mid, Marker.CUBE, c[0] * P, c[1] * P,
                                           0.10, P, P, 0.20, color('island')))
            mid += 1
        for (x0, y0), (x1, y1) in mz.walls():
            horizontal = abs(y1 - y0) < 1e-6
            sx, sy = (abs(x1 - x0) * k, 0.02) if horizontal else (0.02, abs(y1 - y0) * k)
            ma.markers.append(self._marker('walls', mid, Marker.CUBE, (x0 + x1) / 2 * k,
                                           (y0 + y1) / 2 * k, 0.10, sx, sy, 0.20,
                                           color('wall')))
            mid += 1
        for a in mz.arrows:
            if a.points is None:
                continue
            nx, ny = -DXY[a.wall][0], -DXY[a.wall][1]
            ma.markers.append(self._marker('arrows', mid, Marker.ARROW,
                                           a.pos[0] * k + 0.02 * nx, a.pos[1] * k + 0.02 * ny,
                                           0.10, 0.08 + 0.02 * a.length_class, 0.02, 0.02,
                                           color(a.color), yaw=heading_to_yaw(a.points)))
            mid += 1
        for c, col in mz.cubes.items():
            ma.markers.append(self._marker('cubes', mid, Marker.CUBE, c[0] * P, c[1] * P,
                                           0.09, 0.03, 0.03, 0.03, color(col)))
            mid += 1
        for col, (x, y) in mz.deposits.items():
            ma.markers.append(self._marker('deposits', mid, Marker.CYLINDER, x * k, y * k,
                                           0.02, 0.10, 0.10, 0.04, color(col)))
            mid += 1
        return ma


def main(args=None):
    rclpy.init(args=args)
    node = FakeMaze()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
