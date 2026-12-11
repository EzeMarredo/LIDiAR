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
Control en la ESP (control.on_esp): con el firmware nuevo, el lazo de rumbo, el
centrado, el giro hasta un rumbo y el freno con la pared de adelante corren en la
ESP32 a 100 Hz con sus propios sensores (motion.c; sin el retardo ni los huecos del
WiFi), con un lazo de velocidad de giro medido por el giroscopo que corrige lo que
los motores no hacen. Este nodo manda órdenes de alto nivel por /motion/cmd
("avanzá a v con este rumbo", "girá hasta este rumbo") y lee /motion/state. Si la
ESP no publica /motion/state (firmware viejo) o no hay IMU, todo sigue como antes
por /cmd_vel. Las ganancias de la ESP salen de este nodo (sección esp del yaml).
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
                                 DepositDetection, NavCommand, NavStatus)
from caid_navigation import esp_motion
from geometry_msgs.msg import TransformStamped, Twist
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, Float32MultiArray, Int32MultiArray, String
from tf2_ros import TransformBroadcaster

FRONT_FREE = 3.0                                    # lo que manda la ESP sin eco (libre)
DXY = ((0, 1), (1, 0), (0, -1), (-1, 0))          # rumbo 0..3 -> paso en la grilla
START = (0, 0)
FIRST_CELL = (0, 1)
REL = {'straight': 0, 'right': 1, 'left': -1}
REL_NAME = {0: 'recto', 1: 'derecha', -1: 'izquierda', 2: 'media vuelta'}
WAIT = 'wait'               # decisión: todavía no (mirando con la cámara)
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
        # Pared adelante pero más lejos que front_stop + esto: antes de decidir se acerca
        # a la pared. En la pista (2/12) frenaba por odometría 17 cm antes del cruce: los
        # laterales todavía veían las paredes del pasillo, daba "sin salida" y pegaba
        # media vuelta con la flecha a la vista.
        self.wall_approach_tol = float(self._p('maze.wall_approach_tol', 0.06))
        self._wall_app_key = None
        # más lejos que esto en 2 de los 3 ultrasónicos = afuera del laberinto
        self.outside_dist = float(self._p('maze.outside_dist', 1.6))
        # sin camino al inicio en el mapa: volver siguiendo la pared hasta salir
        self.return_wall_follow = bool(self._p('return.wall_follow', True))
        self.return_trail = bool(self._p('return.trail', True))
        self.front_stop = float(self._p('maze.front_stop', 0.07))
        # Lecturas falsas del frontal (crosstalk entre los HC-SR04 que comparten TRIG,
        # eco del piso, el brazo adelante): una caída brusca en un pasillo libre no
        # puede ser real (el robot avanza ~2 cm entre lecturas). El frontal recién
        # vale para frenar o corregir el avance después de front_confirm lecturas
        # seguidas que no saltan más de front_jump m entre sí.
        self.front_jump = float(self._p('maze.front_jump', 0.10))
        self.front_confirm = int(self._p('maze.front_confirm', 2))
        # Frontal "pegado": leía 0.33 m fijo mientras el robot avanzaba (3/12: el piso,
        # la pinza o un cable en el cono). Si las ruedas miden front_stuck_dist de avance
        # y una lectura a menos de front_stuck_max no bajó ni front_stuck_tol, no es
        # algo de adelante: esa lectura se toma como sin eco hasta que cambie o gire.
        self.front_stuck_dist = float(self._p('maze.front_stuck_dist', 0.30))
        self.front_stuck_tol = float(self._p('maze.front_stuck_tol', 0.05))
        self.front_stuck_max = float(self._p('maze.front_stuck_max', 1.0))
        # Los TRES congelados (10/12: frontal 60, izq 56, der 59 sin moverse mientras
        # avanzaba en un pasillo; se apagó la cámara a la vez = sin alimentación): no es
        # un frontal pegado, el robot está a ciegas. Frontal pegado + laterales que
        # tampoco cambiaron + los tres a menos de us_frozen_spread entre sí -> pausa
        # (como sin datos de la ESP) hasta que alguno cambie. 0 = apagado.
        self.us_frozen_spread = float(self._p('maze.us_frozen_spread', 0.10))
        # Anclaje: al sensar una celda ya conocida se compara lo que se ve con el mapa.
        # Si la celda estimada contradice en anchor_min_bad lados y UNA sola vecina ya
        # recorrida coincide (0 contradicciones, anchor_min_good lados confirmados), el
        # robot estaba ahí: se reubica (una celda de error en el avance mezclaba
        # pasillos paralelos y el mapa quedaba corrido).
        self.anchor = bool(self._p('maze.anchor', True))
        self.anchor_min_bad = int(self._p('maze.anchor_min_bad', 2))
        self.anchor_min_good = int(self._p('maze.anchor_min_good', 3))
        # mapear una sola vez: lo que ya se vio de una celda en una pasada anterior no lo
        # cambia lo que ven los sensores al volver a pasar (con la celda un poco corrida
        # inventaba pasajes y paredes y el mapa se rearmaba mal, sobre todo a la vuelta).
        # Solo se completan los lados que el mapa todavía no sabe; las diferencias las
        # usa el anclaje para corregir la celda. Trabarse sigue cerrando pasos.
        self.map_once = bool(self._p('maze.map_once', True))
        self._anchors = 0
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
        # firmware: distancia entre ruedas y "turn > turn_ratio·v" = modo giro en el lugar
        self.wheel_base = float(self._p('odom.wheel_base', 0.15))
        self.fw_turn_ratio = float(self._p('odom.turn_ratio', 0.5))
        self.motor_max_speed = float(self._p('odom.motor_max_speed', 0.29))
        self.edge_margin = float(self._p('odom.side_edge_margin', 0.02))
        # Encoders: la ESP integra el avance con las ruedas sanas y lo publica en
        # /motion/state [8..12] (odom.c). Con eso el avance se MIDE (antes: velocidad
        # pedida x tiempo, que cambia con la batería, el piso y el PWM). encoder_scale
        # corrige el diámetro de rueda; front_gain_encoders: cuánto se le cree a la
        # pared de enfrente frente a los encoders (menos que sin encoders).
        self.use_enc = bool(self._p('odom.encoders', True))
        self.enc_scale = float(self._p('odom.encoder_scale', 1.0))
        self.odom_gain_enc = float(self._p('odom.front_gain_encoders', 0.25))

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
        # pared lateral para CENTRARSE (distinto de maze.side_wall_max, que es para ver
        # aberturas): con 0.60 tomaba como pared lo que veía de reojo en un cruce y
        # se tiraba contra la esquina
        self.center_wall = float(self._p('centering.wall_max', 0.40))
        self.k_lat_d = float(self._p('centering.k_lateral_d', 0.0))
        self._lat_prev = None                           # (t, e) de la lectura anterior
        self._lat_rate = 0.0                            # de/dt [m/s], filtrado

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
        strategy = str(self._p('decision.strategy', 'map'))
        # vision: primero la cámara. En cada cruce sin flecha conocida gira a mirar
        # cada pasillo lateral antes de elegir; sin nada a la vista, el paso menos
        # usado (Trémaux). reactive: regla de la mano. Las dos sin depender del mapa.
        self.vision = strategy == 'vision'
        self.reactive = strategy in ('reactive', 'vision')
        self.look_time = float(self._p('decision.look_time', 1.0))
        # look_sides: en un cruce sin flecha, mirar cada pasillo lateral (girando la
        # cámara o el robot) antes de elegir, y elegir el paso menos usado. false (por
        # defecto): solo flechas y, sin flechas, la regla de la mano. En la pista (2/12)
        # mezclar todo terminaba mal: giró a mirar, vio la flecha débil, la ignoró y la
        # mano lo mandó a un callejón.
        self.look_sides = bool(self._p('decision.look_sides', False))
        self._look = None               # cruce en curso: {'cell', 'todo', 'opts', 'back'}
        self._look_after_turn = False
        # Servo de la cámara (gira izquierda-derecha): en un cruce se gira la cámara
        # para mirar los pasillos laterales en vez de girar el robot entero
        self.pan_look = bool(self._p('camera.pan_look', True))
        self.pan_look_deg = float(self._p('camera.pan_look_deg', 85.0))
        self.pan_arrow_tol = float(self._p('camera.pan_arrow_tol_deg', 20.0))
        self.pan_settle = float(self._p('camera.pan_settle', 0.3))
        self.pan_timeout = float(self._p('camera.pan_timeout', 3.0))
        # hasta dónde gira la cámara de cada lado (el servo no está centrado en 90: un
        # lado llega menos). Un pasillo que no se alcanza a mirar se mira girando el robot.
        self.pan_min = float(self._p('camera.pan_min_deg', -90.0))
        self.pan_max = float(self._p('camera.pan_max_deg', 90.0))
        self.pan_deg = 0.0              # ángulo actual de la cámara (+ = izquierda)
        self._pan_t = None              # último /camera/pan/state
        self._pan_moved_t = -1e9        # última vez que la cámara se movió
        self._pan_cmd = None
        self._pan_cmd_t = -1e9
        self._pan_failed = False
        self.taken = {}                 # (celda, rumbo absoluto) -> veces que salió por ahí
        self.hand = str(self._p('decision.hand', 'right'))            # right | left
        # sin flecha: true = sigue derecho mientras pueda y dobla (hacia 'hand') solo
        # con pared adelante; false = regla de la mano (dobla en cada abertura de ese lado)
        self.straight_first = bool(self._p('decision.straight_first', False))
        # tras un callejón sin salida: avanzando, al abrirse un costado se centra
        # en la abertura (seek_lead m más) y dobla ahí
        self.seek_lead = float(self._p('decision.seek_lead', 0.22))
        self._seek_side = False
        self._side_seen_at = None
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
        # una flecha que apunta a un costado que el sensor da cerrado por poco: si ese
        # lateral lee más que esto (m), se le cree a la flecha (no hay pared pegada)
        self.arrow_trust_side = float(self._p('arrows.trust_side', 0.35))
        # Cada flecha se guarda con su posición en el mapa (odometría + lo que mide la
        # cámara). Es del cruce actual si está a menos de cell/2 + here_margin adelante;
        # más lejos, es de una pared más adelante (sigue derecho hasta ahí). Antes se
        # miraba solo cuán al costado estaba (ahead_y): una flecha vista de lejos se
        # aplicaba en el primer cruce, o se seguía de largo una que era de este.
        self.arrow_here_margin = float(self._p('arrows.here_margin', 0.20))
        # sin flechas del color buscado: seguir una flecha de otro color pendiente (lleva
        # a ese cubo, que la misión agarra al verlo) en vez de la regla de la mano
        self.arrow_follow_other = bool(self._p('arrows.follow_other', True))
        self.colors_left = None         # colores sin entregar (/mission/pending); None = todos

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
        # Agarre con postura fija: el cubo tiene que quedar a us_min..us_max del
        # ultrasónico frontal. Con la cámara se alinea y se acerca; cuando el frontal lee
        # menos de us_range, ajuste fino con el frontal (en la ESP, a pulsos).
        self.app_us = bool(self._p('approach.use_front', False))
        self.app_us_target = float(self._p('approach.us_target', 0.063))
        self.app_us_min = float(self._p('approach.us_min', 0.060))
        self.app_us_max = float(self._p('approach.us_max', 0.065))
        self.app_us_range = float(self._p('approach.us_range', 0.25))
        self.app_us_timeout = float(self._p('approach.us_timeout', 15.0))
        # Brazo automático: la cámara también mide (x del cubo menos lo que avanzó desde
        # esa detección, menos us_x = lo que debería leer el frontal). Si dice que llegó
        # frena aunque el frontal no lo haya medido (un cubo chico se le escapa al haz);
        # en el ajuste fino, si dice que se pasó más de cam_margin de us_min, frena.
        self.app_us_x = float(self._p('approach.us_x', 0.0815))
        self.app_cam_margin = float(self._p('approach.cam_margin', 0.03))
        self._app_us_t0 = None
        # Canasto (NavCommand.DEPOSIT, en el inicio con el cubo): apunta a la zona de su
        # color con la cámara, avanza y frena con el frontal en dep.us_min..us_max (la
        # pared del canasto). El avance queda en offset (no pasa a otra celda): con el
        # RETURN siguiente retrocede lo mismo y queda donde estaba.
        self.dep_us_target = float(self._p('deposit.us_target', 0.06))
        self.dep_us_min = float(self._p('deposit.us_min', 0.05))
        self.dep_us_max = float(self._p('deposit.us_max', 0.07))
        self.dep_us_range = float(self._p('deposit.us_range', 0.20))
        self.dep_speed = float(self._p('deposit.max_speed', 0.10))
        self.dep_max_dist = float(self._p('deposit.max_dist', 0.80))
        self.dep_wait = float(self._p('deposit.wait', 3.0))
        self.dep_fresh = float(self._p('deposit.fresh', 1.0))
        self.dep_timeout = float(self._p('deposit.timeout', 15.0))
        # La cámara también mide: x de la zona (base_link) menos lo que avanzó desde esa
        # detección, menos us_x (el frontal está adelante del centro) = lo que debería
        # leer el frontal. 10/12: cámara 0.59 - 0.08 = 0.51, frontal 0.52. Si la cámara
        # dice que ya llegó (o que se pasó, en el ajuste fino) frena aunque el frontal
        # no lo mida.
        self.dep_us_x = float(self._p('deposit.us_x', 0.0815))
        self.dep_cam_margin = float(self._p('deposit.cam_margin', 0.03))
        self._dep_cam = None            # (t de la detección, x, offset en ese momento)
        self._dep = False               # el APPROACH en curso es al canasto
        self.deposits = {}              # color -> (t, x, y) en base_link
        self._app_yaw = None            # rumbo que apunta al cubo (agarre frontal)
        self._app_det_t = None
        # cámara sin ver el cubo de cerca: sigue derecho si lo vio a menos de blind_x m
        # hace menos de blind_time s, hasta que el frontal lo mide (us_range)
        self.app_blind_x = float(self._p('approach.blind_x', 0.45))
        self.app_blind_time = float(self._p('approach.blind_time', 3.0))
        self.app_keep = float(self._p('approach.keep_going', 1.5))   # s sin detección
        # Brazo manual: frena antes y le pasa el control al operador (no hace falta
        # llegar a us_target). Frontal: el MÍNIMO de las últimas lecturas (un eco
        # perdido lee "lejos", no "cerca"). Cámara: x del cubo cuando lo vio menos lo
        # que avanzó desde entonces. 0 = como antes (ajuste fino hasta us_target).
        self.app_stop_early_cfg = float(self._p('approach.stop_early', 0.0))
        # Brazo AUTOMÁTICO: la garra baja con la postura fija, el cubo tiene que quedar
        # a us_target del frontal (no a stop_early): sin frenado temprano. arm_mode lo
        # pasa el launch y nav_monitor lo cambia en vivo junto con el de la misión.
        self._set_arm_mode(self._p('arm_mode', 'manual'))
        self.app_stop_cam = float(self._p('approach.stop_cam_x', 0.30))
        self._app_cam = None            # (t de la detección, avance en ese momento)
        # Agarre de COSTADO (approach.mode: side): con la cámara al frente se acerca
        # apuntando a que el cubo le pase por la derecha; cerca, la ESP avanza a pulsos
        # hasta que el ultrasónico derecho lo mide a side_min..side_max, y la cámara
        # girada a la derecha (side_cam_pan) confirma que lo ve. Ahí APPROACH_DONE.
        self.app_mode = str(self._p('approach.mode', 'front'))         # front | side
        # distancia de agarre al ultrasónico derecho (OJO: no es maze.side_target, la
        # lectura lateral con el robot centrado; antes se pisaban y el centrado creía
        # que centrado era estar a 8.5 cm de la pared)
        self.side_target_us = float(self._p('approach.side_target', 0.085))
        self.side_min = float(self._p('approach.side_min', 0.075))
        self.side_max = float(self._p('approach.side_max', 0.095))
        self.side_us_y = float(self._p('approach.side_us_y', 0.07))   # ultrasónico derecho
        self.cube_half = float(self._p('approach.cube_half', 0.01))
        self.side_handover = float(self._p('approach.side_handover', 0.35))
        self.side_timeout = float(self._p('approach.side_timeout', 20.0))
        self.side_cam_pan = float(self._p('approach.side_cam_pan', -90.0))
        self.side_need_cam = bool(self._p('approach.side_need_camera', True))
        self.side_cam_wait = float(self._p('approach.side_cam_wait', 2.0))
        self.side_pulse = float(self._p('approach.side_pulse', 0.12))     # s por pulso
        self.side_max_pulses = int(self._p('approach.side_max_pulses', 60))
        self.side_front_min = float(self._p('approach.side_front_min', 0.08))
        self._side_phase = None         # None (cámara) | 'creep' | 'confirm'
        self._side_t = 0.0
        self._side_cam_t = None
        self._side_pulse = None         # pulsos: {'end', 'mark', 'n', 'dir', 'near', 'yaw'}
        # pared adelante mientras se acerca con la cámara: retrocede y vuelve a apuntar
        self.side_front_guard = float(self._p('approach.side_front_guard', 0.15))
        self.side_backoffs = int(self._p('approach.side_backoffs', 2))
        # cubo perdido de vista estando a menos de esto (m): sigue con los pulsos
        self.side_lost_close = float(self._p('approach.side_lost_close', 0.60))
        self._side_backoff_n = 0
        self._side_track_pan = None     # la cámara sigue al cubo mientras se acerca
        # Ponerse de costado PARALELO: en vez de apuntar a un punto al lado del cubo
        # (llegaba en diagonal), se corre de carril: va paralelo al pasillo a la
        # distancia de la pared izquierda que deja el cubo a side_target del derecho.
        self.side_k_lane = float(self._p('approach.side_k_lane', 5.0))   # rad por m
        self.side_max_ang = math.radians(float(self._p('approach.side_max_angle_deg', 30.0)))
        # retrocede hasta tener el cubo a esto (m) para poder correrse de carril
        self.side_backoff_x = float(self._p('approach.side_backoff_x', 0.55))
        self.side_lane_tol = float(self._p('approach.side_lane_tol', 0.04))
        self.side_blind = float(self._p('approach.side_blind', 4.0))   # s sin ver el cubo
        # Marco fijo del acercamiento: origen donde empezó, x a lo largo de psi. La pose
        # del robot sale del IMU y del avance; la del cubo, de la cámara. (Antes el carril
        # se medía con la pared izquierda: en zonas abiertas daba cualquier cosa.)
        self._sf = None
        self._side_backoff_wall = False
        self._us_count = 0              # lecturas ultrasónicas recibidas

        # ---------- control en la ESP (/motion/cmd) ----------
        self.on_esp = bool(self._p('control.on_esp', False))
        self.esp_state_timeout = float(self._p('control.state_timeout', 0.6))
        # ganancias que se mandan a la ESP: las que ya existen acá (centering, turn) se
        # reusan; las propias del lazo de la ESP van en esp.*
        shared = {'k_heading': self.k_head, 'k_lateral': self.k_lat,
                  'max_correction_deg': math.degrees(self.max_corr), 'dead_zone': self.dead,
                  'center_wall': self.center_wall, 'align_rate': self.align_rate,
                  'align_max_error': self.align_max_e, 'w_max': self.w_max,
                  'turn_kp': self.turn_kp, 'turn_tol_deg': math.degrees(self.turn_tol),
                  'turn_stop_lead': self.stop_lead}
        self.esp_params = {}
        for name, default in esp_motion.PARAMS_DEFAULT:
            if name == 'side_target':
                continue                    # el aprendido (self.side_target)
            self.esp_params[name] = float(self._p(f'esp.{name}', shared.get(name, default)))
        self._esp_req = None            # orden de este ciclo: [modo, ...]
        self._esp_key = None            # (fase, inicio de fase, modo): otra = seq nuevo
        self._esp_seq = 0
        self._esp_state = None          # (t, [seq, modo, estado, ...]) de /motion/state
        self._esp_params_t = -1e9
        self._esp_stop_ticks = 0
        self._esp_was_alive = False

        self.publish_tf = bool(self._p('tf.publish', True))
        self.map_frame = str(self._p('tf.map_frame', 'map'))
        self.base_frame = str(self._p('tf.base_frame', 'base_footprint'))

        # ---------- estado ----------
        self.front = self.left = self.right = None      # metros, None = sin lectura
        self._front_raw_prev = None                     # lectura frontal anterior
        self._front_stuck_ref = None                    # (lectura, avance de las ruedas)
        self._front_stuck_val = None                    # lectura pegada que se ignora
        self._us_frozen = None                          # (f, l, r) congelados: pausa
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
        # color -> (t, rumbo absoluto, y en base_link, rumbo del robot al verla,
        #           x, y en el mapa [m] o None sin posición)
        self.react_arrows = {}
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
        self._ticks_first = None                        # primera lectura de los encoders
        self._ticks_alive = False                       # alguna vez cambiaron
        self._last_ticks = None
        self._enc = None                                # (avance, v, x, y, ruedas) de la ESP
        self._enc_first = None
        self._enc_alive = False                         # el avance cambió alguna vez
        self._enc_bad = False                           # no coincide con el frontal: no se usa
        self._enc_last = None
        self._denc = 0.0                                # avance medido en este ciclo [m]
        self._enc_check = None
        self._enc_strikes = 0
        self._prog_enc = 0.0
        self._enc_warned = False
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
        self._lost_return = False       # volviendo sin camino en el mapa: sigue la pared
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
        self.motion_pub = self.create_publisher(Float32MultiArray, '/motion/cmd', 10)
        # manejo del operador mientras la navegación está quieta (HOLD: agarre o
        # depósito manual). Lo reenvía a la ESP como VEL sin freno frontal.
        self._op_cmd, self._op_t = (0.0, 0.0), None
        self.create_subscription(Twist, '/operator/cmd_vel', self._on_operator, 10)
        self.create_subscription(Float32MultiArray, '/motion/state', self._on_motion_state,
                                 qos_profile_sensor_data)
        self.pan_pub = self.create_publisher(Float32, '/camera/pan/command', 10)
        self.create_subscription(Float32, '/camera/pan/state', self._on_pan_state, 10)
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
        self.create_subscription(DepositDetection, '/perception/deposit', self._on_deposit, 10)
        self.create_subscription(NavCommand, '/navigation/command', self._on_cmd, 10)
        self.create_subscription(String, '/mission/pending', self._on_pending, 10)
        self.create_timer(1.0 / self.rate, self._loop)
        self.create_timer(0.1, self._publish_status)
        self.create_timer(0.5, self._publish_map)

        # en vivo (panel nav_monitor o ros2 param set): velocidad de avance
        self.add_on_set_parameters_callback(self._on_set_params)

        self.get_logger().info(
            f'navigation_node listo (celda {self.cell} m, odometría {self.odom_mode}, '
            f'giros por {self.turn_mode}, pasar de largo por pasillos: {self.pass_through}, '
            f'control en la ESP: {self.on_esp})')

    V_LIN_RANGE = (0.05, 0.40)      # m/s: speed.linear que se acepta en vivo

    def _on_set_params(self, params):
        for p in params:
            if p.name == 'speed.linear':
                try:
                    v = float(p.value)
                except (TypeError, ValueError):
                    return SetParametersResult(successful=False, reason='tiene que ser un número')
                lo, hi = self.V_LIN_RANGE
                if not lo <= v <= hi:
                    return SetParametersResult(successful=False,
                                               reason=f'fuera de rango ({lo}-{hi} m/s)')
        for p in params:
            if p.name == 'arm_mode':
                self._set_arm_mode(p.value)
            if p.name == 'speed.linear':
                self.v_cruise = float(p.value)
                # la escala de velocidad aprendida es para la velocidad de antes: se
                # vuelve a medir sola con la próxima pared (odom.adapt_speed_scale)
                self._front_prev = None
                self.get_logger().info(f'velocidad de avance: {self.v_cruise:.2f} m/s')
        return SetParametersResult(successful=True)

    def _set_arm_mode(self, mode):
        auto = str(mode).strip().lower() == 'auto'
        self.app_stop_early = 0.0 if auto else self.app_stop_early_cfg
        txt = 'automático: ajuste fino hasta us_target' if auto else 'manual'
        self.get_logger().info(f'brazo {txt} (stop_early {self.app_stop_early:.2f} m)')

    # ================= helpers =================
    def _p(self, name, default):
        desc = ParameterDescriptor(dynamic_typing=True)
        return self.declare_parameter(name, default, desc).value

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @property
    def cell_xy(self):
        return self._cell_xy

    @cell_xy.setter
    def cell_xy(self, cell):
        # Cada cambio de celda (avance, acercamiento, recuperación, re-anclaje) pasa
        # por acá y alimenta el rastro para volver por donde vino.
        self._cell_xy = cell
        self._trail_push(cell)
        visits = getattr(self, '_visits', None)
        if visits is not None:
            visits[cell] = visits.get(cell, 0) + 1

    def _trail_push(self, cell):
        """
        Rastro: las celdas recorridas, en orden, sin las vueltas en círculo.

        Volver por donde vino es recorrerlo al revés. Si la celda ya está en el rastro
        (volvió sobre sus pasos, o cerró un ciclo) se corta ahí: lo que quedó en el
        medio era un callejón o una vuelta de más. Si no es vecina de la última
        (re-anclaje, celda puesta a mano) el rastro empieza de nuevo.
        """
        trail = getattr(self, '_trail', [])
        if trail and trail[-1] == cell:
            return
        if cell in trail:
            del trail[trail.index(cell) + 1:]
        elif trail and (cell[0] - trail[-1][0], cell[1] - trail[-1][1]) in DXY:
            trail.append(cell)
        else:
            trail[:] = [cell]
        self._trail = trail

    def _trail_next(self):
        """La celda anterior del rastro, si el paso hasta ella sigue abierto."""
        trail = getattr(self, '_trail', [])
        if len(trail) < 2 or trail[-1] != self.cell_xy or trail[0] != START:
            # cortado (re-anclaje, salto): no lleva al inicio. Antes lo seguía igual y
            # en la pista (3/12) iba y venía entre (0,1) y (-1,1) con el inicio al lado
            return None
        prev = trail[-2]
        if edge(self.cell_xy, prev) not in self.edges:
            # se trabó o había pared ahí: el rastro no sirve más. Se descarta entero: si
            # no, en la celda de al lado volvía a mandarlo acá y el mapa lo mandaba de
            # vuelta (4/12, azul: iba y venía entre (-3,4) y (-3,5) hasta el STOP)
            trail.clear()
            return None
        return prev

    def _reset_pose(self):
        self._trail = []
        self.cell_xy = START
        self.heading = 0
        self.offset = 0.0           # avance desde el centro de cell_xy, en el rumbo actual [m]
        # yaw del IMU que corresponde al rumbo actual (se toma al llegar el primer dato:
        # el robot arranca alineado con el laberinto)
        self.yaw_target = None

    def _reset_map(self):
        self._visits = None
        self._reset_pose()
        self._visits = {START: 1}   # veces que se entró a cada celda (anclaje)
        self._sensed = {}           # celda -> pasada (_visits) en que se la miró por última vez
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
        self.walls = set()          # pasos que los sensores vieron cerrados (para volver)
        self._pan_failed = False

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

    def _hopeful_neighbors(self, cell):
        """
        Vecinos para volver cuando el mapa no tiene camino.

        Navegando por flechas la celda estimada se corre y el mapa queda cortado
        (o un "trabado" falso cerró el único paso): volver decía "no conozco un
        camino" con el inicio a la vista. Acá vale cualquier paso entre celdas
        recorridas que los sensores no hayan visto cerrado; si al final hay pared,
        el robot frena contra ella, la anota y busca otro.
        """
        out = []
        for n in (step(cell, h) for h in range(4)):
            e = edge(cell, n)
            if e in self.edges:
                out.append(n)
            elif (e not in self.walls and n in self.visited and n != START
                    and cell != START and n not in self.outside
                    and cell not in self.outside):
                out.append(n)
        return out

    def _bfs(self, start, is_goal, neighbors=None):
        neighbors = neighbors or self._open_neighbors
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
            for n in neighbors(c):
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

    def _esp_alive(self):
        """La ESP tiene el control nuevo (publica /motion/state) y llegó hace poco."""
        return (self.on_esp and self._esp_state is not None
                and self._now() - self._esp_state[0] <= self.esp_state_timeout)

    def _esp_ready(self):
        """Se puede delegar el movimiento a la ESP (con IMU y rumbo de referencia)."""
        return self._esp_alive() and self._imu_ok() and self.yaw_target is not None

    def _esp_request(self, mode, *args):
        """Orden de este ciclo para /motion/cmd. Devuelve su número de secuencia."""
        key = (self.phase, self._phase_t0, mode)
        if key != self._esp_key:
            self._esp_key = key
            self._esp_seq += 1
        self._esp_req = [float(self._esp_seq), float(mode)] + [float(a) for a in args]
        return self._esp_seq

    def _esp_fwd(self, v, lateral, align=False, front_stop=0.0):
        flags = ((esp_motion.FLAG_LATERAL if lateral else 0)
                 | (esp_motion.FLAG_ALIGN if align else 0))
        yaw = math.atan2(math.sin(self.yaw_target), math.cos(self.yaw_target))
        return self._esp_request(esp_motion.FWD, v, yaw, front_stop, flags)

    def _on_motion_state(self, msg):
        if len(msg.data) >= 13 and all(math.isfinite(v) for v in msg.data[8:13]):
            self._enc = tuple(float(v) for v in msg.data[8:13])
            if self._enc_first is None:
                self._enc_first = self._enc[0]
            elif not self._enc_alive and abs(self._enc[0] - self._enc_first) > 1e-4:
                self._enc_alive = True
                self.get_logger().info('Encoders vivos: el avance se mide con las ruedas '
                                       f'(ruedas en uso {self._enc_wheels()})')
        if len(msg.data) >= 3:
            self._esp_state = (self._now(), list(msg.data))
            if self.on_esp and not self._esp_was_alive:
                self._esp_was_alive = True
                self.get_logger().info('La ESP tiene el control de movimiento (/motion/state): '
                                       'rumbo, centrado y giros corren en la ESP')

    def _enc_wheels(self):
        m = int(self._enc[4]) if self._enc is not None else 0
        return ' '.join(n for i, n in enumerate(('FL', 'FR', 'RL', 'RR')) if m & (1 << i)) or '-'

    def _enc_ok(self):
        """Hay avance medido por los encoders de la ESP (alguna rueda sana)."""
        return (self.use_enc and not self._enc_bad and self._enc_alive
                and self._enc is not None and int(self._enc[4]) != 0 and self._esp_alive())

    def _enc_step(self):
        """Avance medido desde el ciclo anterior (0 sin encoders)."""
        if self._enc is None:
            self._denc = 0.0
            return
        d = self._enc[0]
        delta = 0.0 if self._enc_last is None else d - self._enc_last
        self._enc_last = d
        self._denc = delta * self.enc_scale if self._enc_ok() else 0.0

    def _enc_sanity(self):
        """
        Deja de usar los encoders si no miden.

        Cable suelto, todos sin pulsos: el frontal se acerca a una pared y el avance
        medido no cambia. Ahí vuelve a la odometría por tiempo.
        """
        f = self.front
        if (not self._enc_ok() or self.phase != Phase.MOVE or self._v_cmd <= 0.0
                or f is None or f > self.front_odom_max or not self._front_trusted()):
            self._enc_check = None
            return
        d = self._enc[0]
        if self._enc_check is None or f > self._enc_check[0] + 0.05:
            self._enc_check = (f, d)
            return
        f0, d0 = self._enc_check
        if f0 - f >= 0.30:
            # no miden (cable suelto) o miden de más (una rueda que cuenta el doble: en
            # la pista del 2/12 el mapa salía estirado 1.6x). Dos tramos seguidos mal
            # (un eco falso del frontal no alcanza) y se dejan de usar.
            ratio = abs(d - d0) / (f0 - f)
            if ratio < 0.5 or ratio > 1.5:
                self._enc_strikes += 1
                if self._enc_strikes >= 2:
                    self._enc_bad = True
                    self.get_logger().error(
                        f'Encoders: el frontal se acercó {f0 - f:.2f} m y las ruedas '
                        f'midieron {abs(d - d0):.2f} m. Dejo de usarlos (avance por tiempo)')
            else:
                self._enc_strikes = 0
            self._enc_check = (f, d)

    def _on_operator(self, msg):
        self._op_cmd = (float(msg.linear.x), float(msg.angular.z))
        self._op_t = self._now()

    def _operator_driving(self, t):
        """El operador mandó una orden de manejo hace menos de 0.5 s."""
        return self._op_t is not None and t - self._op_t <= 0.5

    def _on_pending(self, msg):
        cols = [c.strip().lower() for c in msg.data.split(',') if c.strip()]
        self.colors_left = cols

    def _publish_motion(self, tw):
        """Publica la orden del ciclo en /motion/cmd (y, quieto, las ganancias)."""
        req = self._esp_req
        if req is None:
            if tw.linear.x == 0.0 and tw.angular.z == 0.0:
                self._esp_request(esp_motion.STOP)
            else:                           # sin IMU: lazo abierto, como /cmd_vel
                self._esp_request(esp_motion.VEL, tw.linear.x, tw.angular.z)
            req = self._esp_req
        stopped = int(req[1]) == esp_motion.STOP
        self._esp_stop_ticks = self._esp_stop_ticks + 1 if stopped else 0
        now = self._now()
        # Las ganancias van en otro mensaje del mismo tópico. La ESP guarda solo el
        # último mensaje sin leer: se mandan en lugar de un STOP con el robot ya
        # frenado (nunca en lugar de una orden de movimiento).
        if self._esp_stop_ticks >= 3 and now - self._esp_params_t >= 1.0:
            self._esp_params_t = now
            vals = [self.side_target if n == 'side_target' else self.esp_params[n]
                    for n in esp_motion.PARAM_NAMES]
            self.motion_pub.publish(Float32MultiArray(
                data=[0.0, float(esp_motion.PARAMS)] + vals))
            return
        self.motion_pub.publish(Float32MultiArray(data=req))

    # ---------- servo de la cámara ----------
    def _on_pan_state(self, msg):
        deg, now = float(msg.data), self._now()
        if self._pan_t is not None and abs(deg - self.pan_deg) > 0.5:
            self._pan_moved_t = now
        self.pan_deg, self._pan_t = deg, now

    def _pan_alive(self):
        return self._pan_t is not None and self._now() - self._pan_t <= 1.0

    def _pan_usable(self):
        """Se puede mirar los pasillos girando la cámara (en vez del robot)."""
        return self.vision and self.pan_look and self._pan_alive() and not self._pan_failed

    def _set_pan(self, deg):
        """Pide un ángulo a la cámara (solo si cambia, o si no llegó en 1 s)."""
        now = self._now()
        if (deg != self._pan_cmd or (now - self._pan_cmd_t > 1.0
                                     and abs(self.pan_deg - deg) > 3.0)):
            self._pan_cmd, self._pan_cmd_t = deg, now
            self.pan_pub.publish(Float32(data=float(deg)))

    def _pan_ready(self, deg):
        """La cámara llegó al ángulo y está quieta hace pan_settle s."""
        return (self._pan_alive() and abs(self.pan_deg - deg) <= 3.0
                and self._now() - self._pan_moved_t >= self.pan_settle)

    def _pan_look_step(self):
        """
        Mirando un pasillo con la cámara girada: True mientras hay que esperar.

        Espera que la cámara llegue al ángulo y mira look_time s; después saca ese
        pasillo de la lista y deja que la decisión siga (el próximo pasillo, o elegir).
        """
        lk = self._look
        if lk is None or lk.get('pan_dir') is None or lk.get('found') is not None:
            return False
        now = self._now()
        if (not self._pan_ready(lk['pan_deg']) and self._pan_alive()
                and self._pan_moved_t > lk['pan_t0']       # se movió (no es un servo muerto)
                and now - lk['pan_t0'] > 0.5 and now - self._pan_moved_t >= self.pan_settle
                and abs(self.pan_deg - lk['pan_deg']) > 3.0):
            # la cámara se quedó quieta antes de llegar: el servo no da para ese lado
            if abs(self.pan_deg) >= 90.0 - self.pan_arrow_tol:
                lk['pan_deg'] = self.pan_deg        # llega lo suficiente: se usa así
            else:
                lk['robot_look'] = lk['pan_dir']    # ese costado se mira girando el robot
                lk['pan_dir'] = None
                self.get_logger().info('la cámara no llega a mirar ese pasillo: giro el robot')
                return False
        if not self._pan_ready(lk['pan_deg']):
            if now - lk['pan_t0'] > self.pan_timeout:
                self._pan_failed = True
                lk['pan_dir'] = None
                self.get_logger().warn('la cámara no gira (sin respuesta del servo): miro '
                                       'los pasillos girando el robot')
                return False
            return True
        if lk.get('pan_seen_t') is None:
            lk['pan_seen_t'] = now
        if now - lk['pan_seen_t'] < self.look_time:
            return True
        lk['todo'] = [d for d in lk['todo'] if d != lk['pan_dir']]
        lk['pan_dir'] = None
        return False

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
        lw = l is not None and l < self.center_wall
        rw = r is not None and r < self.center_wall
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
        if self._us_frozen is not None:
            tol = self.front_stuck_tol
            if any(v is None or abs(v - z) > tol
                   for v, z in zip((self.front, self.left, self.right), self._us_frozen)):
                self._us_frozen = None
                self.get_logger().info('ultrasónicos: vuelven a medir')
        self.front = self._front_unstuck(self.front)
        self._us_t = self._now()
        self._us_count += 1
        self._us_hist.append((self.front, self.left, self.right))
        f, prev = self.front, self._front_raw_prev
        if f is not None and prev is not None and abs(f - prev) <= self.front_jump:
            self._front_steady += 1
        else:
            self._front_steady = 0
        self._front_raw_prev = f
        self._learn_side_target()
        e, _ = self._lateral_error()
        t = self._us_t
        if e is None:
            self._lat_prev, self._lat_rate = None, 0.0
        else:
            if self._lat_prev is not None and 0.0 < t - self._lat_prev[0] < 0.5:
                rate = (e - self._lat_prev[1]) / (t - self._lat_prev[0])
                self._lat_rate += 0.5 * (rate - self._lat_rate)
            self._lat_prev = (t, e)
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
                and l < self.center_wall and r < self.center_wall):
            c = (l + r) / 2.0
            if 0.02 < c < self.center_wall:
                self.side_target += 0.1 * (c - self.side_target)

    def _front_unstuck(self, f):
        """
        Devuelve f, o FRONT_FREE si es la lectura pegada (ver maze.front_stuck_*).

        FRONT_FREE (3 m) es lo que manda la ESP sin eco = paso libre. No None: None es
        "sensor sin respuesta" y _sense_cell lo cuenta como pared (eso inventaba
        paredes adelante cada vez que se detectaba el frontal pegado).
        """
        sv = self._front_stuck_val
        if sv is not None:
            if f is not None and abs(f - sv) <= self.front_stuck_tol:
                return FRONT_FREE
            if f is not None:
                self._front_stuck_val = None    # cambió: vuelve a medir de verdad
                self.get_logger().info(f'frontal: vuelve a medir ({f * 100:.0f} cm)')
        if (self.front_stuck_dist <= 0.0 or f is None or f > self.front_stuck_max
                or self.phase != Phase.MOVE or self._v_cmd <= 0.0 or not self._enc_ok()):
            self._front_stuck_ref = None
            return f
        d = self._enc[0] * self.enc_scale
        ref = self._front_stuck_ref
        if ref is None or ref[0] - f > self.front_stuck_tol or f - ref[0] > self.front_stuck_tol:
            # se acercó (o saltó): medir desde acá
            self._front_stuck_ref = (f, d, self.left, self.right)
            return f
        if d - ref[1] >= self.front_stuck_dist and self._us_all_frozen(f, ref):
            self._us_frozen, self._front_stuck_ref = (f, self.left, self.right), None
            self.get_logger().error(
                f'ultrasónicos CONGELADOS (frontal {f * 100:.0f}, izq {self.left * 100:.0f}, '
                f'der {self.right * 100:.0f} cm sin cambiar en {(d - ref[1]) * 100:.0f} cm de '
                f'avance): freno — revisar la alimentación de los sensores')
            return f
        if d - ref[1] >= self.front_stuck_dist:
            self._front_stuck_val, self._front_stuck_ref = f, None
            self.detail = (f'frontal pegado en {f * 100:.0f} cm (avancé {(d - ref[1]) * 100:.0f}'
                           f' cm y no bajó): lo ignoro')
            self.get_logger().warn(self.detail + ' — revisar el sensor (piso, pinza, cable)')
            # las lecturas pegadas que ya estaban en el historial (la decisión usa la
            # mediana de las últimas) también pasan a libre
            tol = self.front_stuck_tol
            for i, (hf, hl, hr) in enumerate(self._us_hist):
                if hf is not None and abs(hf - f) <= tol:
                    self._us_hist[i] = (FRONT_FREE, hl, hr)
            return FRONT_FREE
        return f

    def _us_all_frozen(self, f, ref):
        """Los tres ultrasónicos fijos y casi iguales mientras avanzaba (sin alimentación)."""
        if self.us_frozen_spread <= 0.0:
            return False
        l, r, l0, r0 = self.left, self.right, ref[2], ref[3]
        if None in (l, r, l0, r0):
            return False
        tol = self.front_stuck_tol
        return (abs(l - l0) <= tol and abs(r - r0) <= tol
                and max(f, l, r) - min(f, l, r) <= self.us_frozen_spread)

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

    def _esp_v_cap(self):
        """
        Avance máximo que deja la ESP mientras corrige el rumbo (control en la ESP).

        A velocidad alta los dos lados van casi al 100 %: para poder girar, motion.c baja
        el avance a MAX_WHEEL_SPEED - |giro|·wheel_base/2 (mínimo 30 %). El giro que
        manda está en /motion/state. Sin descontarlo, la odometría sumaba de más y el
        mapa se estiraba.
        """
        st = self._esp_state[1] if self._esp_alive() else None
        if st is None or len(st) < 7 or int(st[1]) != esp_motion.FWD:
            return None
        vm = self.motor_max_speed
        u = abs(float(st[6])) * self.wheel_base / 2.0
        return max(vm - u, 0.3 * vm)

    def _motor_speed(self, v):
        """Velocidad que da el firmware para un comando v (sin speed_scale), con signo."""
        a = abs(v)
        if a < 1e-3:
            return 0.0
        cap = self._esp_v_cap()
        if cap is not None and a > cap:
            a = cap
            v = math.copysign(cap, v)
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
        gain = self.odom_gain_enc if self._enc_ok() else self.odom_gain
        self.offset += gain * (meas - self.offset)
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
        if self.ticks is not None and not self._ticks_alive:
            # encoders sin conectar publican [0, 0, 0, 0] siempre: con eso "no avanza"
            # y daba trabado a los 1.5 s en cualquier pasillo largo
            if self._ticks_first is None:
                self._ticks_first = self.ticks
            elif self.ticks != self._ticks_first:
                self._ticks_alive = True

    def _on_arrows(self, msg):
        if self.phase == Phase.TURN:        # la dirección relativa cambia mientras gira
            return
        # una imagen tomada durante el giro (o antes) que llega después: su dirección
        # relativa y su posición son de otra orientación. Se usa la marca de tiempo
        # de la imagen, no la de llegada.
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp and stamp < self._turn_end_t + self.arrow_turn_guard:
            return
        q = 0                           # cámara girada: cuartos de vuelta a la izquierda
        if self._pan_alive():
            if stamp and stamp < self._pan_moved_t + self.pan_settle:
                return                  # imagen con la cámara girando
            q = int(round(self.pan_deg / 90.0))
            if abs(self.pan_deg - 90.0 * q) > self.pan_arrow_tol:
                return                  # en diagonal: no se sabe a qué pared mira
        lk = self._look
        # De cada color, la flecha más cercana: en la pista (2/12) se veían dos verdes
        # (izquierda a 0.6 m, derecha a 1.6 m) y quedaba guardada la lejana.
        nearest = {}
        for a in msg.arrows:
            c = a.color.strip().lower()
            d = a.position.x if a.position_valid else 1e3
            if c not in nearest or d < nearest[c][0]:
                nearest[c] = (d, a)
        for a in [v[1] for v in nearest.values()]:
            rel = ARROW_REL.get(a.direction)
            color = a.color.strip().lower()
            if color and rel is None and a.confidence >= self.arrow_min_conf:
                if not self.target or color == self.target:
                    self._unknown_arrow_t = self._now()   # se ve, falta el sentido
                continue
            if rel is None or not color or a.confidence < self.arrow_min_conf:
                continue
            abs_dir = (self.heading - q + rel) % 4
            if (lk is not None and lk.get('pan_dir') is not None and q != 0
                    and (not self.target or color == self.target)):
                lk['found'] = (lk['pan_dir'], color)    # flecha en el pasillo que se mira
            if self.reactive:
                # se guarda la última vista de cada color: vale para el próximo cruce
                if (not a.position_valid
                        or math.hypot(a.position.x, a.position.y) <= self.arrow_max_dist):
                    y = a.position.y if a.position_valid else None
                    wx, wy = (self._map_point(a.position.x, a.position.y)
                              if a.position_valid else (None, None))
                    self.react_arrows[color] = (self._now(), abs_dir, y, self.heading, wx, wy)
                continue
            if a.position_valid and math.hypot(a.position.x, a.position.y) > self.arrow_max_dist:
                continue                    # muy lejos para ubicarla (la misión sí la usa)
            if a.position_valid and a.position.x > 0.0:
                cell = self._arrow_cell(a.position.x, a.position.y)
                if cell != START:
                    self._vote_arrow(cell, color, abs_dir)
            else:
                self.pending[color] = (self._now(), abs_dir)

    def _robot_xy(self):
        """Posición del robot en el mapa [m] (centro de la celda + avance)."""
        dx, dy = DXY[self.heading]
        return (self.cell_xy[0] * self.cell + self.offset * dx,
                self.cell_xy[1] * self.cell + self.offset * dy)

    def _map_point(self, x, y):
        """Punto (x, y) de base_link en el mapa [m]."""
        rx, ry = self._robot_xy()
        hx, hy = DXY[self.heading]
        lx, ly = DXY[(self.heading + 3) % 4]
        return (rx + x * hx + y * lx, ry + x * hy + y * ly)

    def _arrow_where(self, a):
        """
        Dónde está la flecha respecto del robot, con su posición en el mapa.

        'here': es de este cruce (en la pared de enfrente o a los costados)
        'ahead': de una pared más adelante en este rumbo (hay que seguir derecho)
        'behind': quedó atrás
        None: sin posición (se usa la regla de antes)
        """
        if len(a) < 6 or a[4] is None:
            return None, None
        rx, ry = self._robot_xy()
        hx, hy = DXY[self.heading]
        along = (a[4] - rx) * hx + (a[5] - ry) * hy
        if along > self.cell / 2.0 + self.arrow_here_margin:
            return 'ahead', along
        if along < -(self.cell / 2.0 + self.arrow_here_margin):
            return 'behind', along
        return 'here', along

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

    def _on_deposit(self, msg):
        color = msg.color.strip().lower()
        if msg.found and msg.position_valid and color:
            self.deposits[color] = (self._now(), msg.position.x, msg.position.y)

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
        elif m in (NavCommand.APPROACH, NavCommand.DEPOSIT):
            self._dep = m == NavCommand.DEPOSIT
            self._dep_cam = None
            m = NavCommand.APPROACH
            self.mode = m
            self._app_us_t0 = None
            self._app_yaw, self._app_det_t = None, None
            self._app_cam = None
            self._side_phase, self._side_cam_t, self._side_pulse = None, None, None
            self._side_backoff_n, self._side_track_pan, self._sf = 0, None, None
            self.status, self.detail = NavStatus.APPROACHING, (
                f'acercándome al canasto {self.target}' if self._dep
                else f'acercándome al cubo {self.target}')
            self._start(Phase.APPROACH)
        elif m in (NavCommand.EXPLORE, NavCommand.RETURN, NavCommand.GOTO):
            self._dep = False
            self.mode = m
            if m == NavCommand.EXPLORE:
                self.arrows_used = set()
                self._explore_pass = 1
            self.goal = START if m == NavCommand.RETURN else (msg.goal_x, msg.goal_y)
            self._lost_return = False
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
        if self._enc_ok():
            return self._denc                   # medido por la ESP, ya con signo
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
                # término D (centering.k_lateral_d): velocidad con que se acerca a la pared
                de = self._lat_rate if self.k_lat_d else 0.0
                corr = max(-self.max_corr, min(self.max_corr, self.k_lat * e + self.k_lat_d * de))
                if align and abs(e) < self.align_max_e:
                    # con una sola pared, e depende de side_target (aprendido): la mitad
                    rate = self.align_rate if both else 0.5 * self.align_rate
                    self.yaw_target += rate * corr * dt
        w = self.k_head * (self.yaw_target + corr - self._yaw_now())
        return max(-self.w_max, min(self.w_max, w))

    def _w_out(self, w, v):
        """
        Giro a mandar avanzando, compensando el firmware.

        El firmware lleva cada rueda de su potencia mínima (60 %) a 100 %: la
        diferencia entre ruedas, que es lo que hace girar, queda multiplicada por
        (1 − motor_min_frac) ≈ 0.41. El robot corregía con el 41 % de lo pedido y
        se iba contra las paredes. Además, si turn > turn_ratio·v el firmware pasa
        a "giro en el lugar" (otra potencia mínima): se limita para no cruzarlo.
        """
        if self.motor_min_frac > 0.0:
            w /= (1.0 - self.motor_min_frac)
        if self.wheel_base > 0.0 and abs(v) > 1e-3:
            w_lim = 0.95 * self.fw_turn_ratio * abs(v) * 2.0 / self.wheel_base
            w = max(-w_lim, min(w_lim, w))
        return w

    def _loop(self):
        t = self._now()
        dt = t - self._last_loop_t
        self._last_loop_t = t
        dticks = self._tick_delta()
        self._enc_step()
        self._enc_sanity()
        if self.phase in (Phase.SETTLE, Phase.HOLD) and self._enc_ok():
            # quieto (o frenando): lo que sigue rodando por inercia también es avance
            self.offset += self._denc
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

        # la cámara la maneja la navegación mientras tiene una orden (quieta, la deja
        # para el operador): adelante, salvo mirando un pasillo
        if self._pan_alive() and self.vision and self.pan_look and self.mode in (
                NavCommand.EXPLORE, NavCommand.APPROACH, NavCommand.RETURN, NavCommand.GOTO):
            lk = self._look
            looking = lk is not None and lk.get('pan_dir') is not None and \
                lk.get('found') is None
            if self.mode == NavCommand.APPROACH and self._side_phase in ('creep', 'confirm'):
                self._set_pan(self.side_cam_pan)     # agarre de costado: cámara a la derecha
            elif self.mode == NavCommand.APPROACH and self._side_track_pan is not None:
                self._set_pan(self._side_track_pan)  # sigue al cubo mientras se acerca
            else:
                self._set_pan(lk['pan_deg'] if looking else 0.0)

        tw = Twist()
        self._esp_req = None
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
        elif self.phase == Phase.HOLD and self._operator_driving(t):
            v, w = self._op_cmd
            tw.linear.x, tw.angular.z = v, w
            self._esp_request(esp_motion.VEL, v, w, -1.0)   # -1: sin freno frontal

        if tw.linear.x != self._v_cmd:
            self._v_steady_since = t
        self._v_cmd = tw.linear.x
        # siempre, incluso ceros: watchdog de la ESP32
        if self._esp_alive():
            self._publish_motion(tw)
        else:
            if self._esp_was_alive:
                self._esp_was_alive = False
                self.get_logger().warn('La ESP dejó de publicar /motion/state: control por '
                                       '/cmd_vel desde la PC')
            self.cmd_pub.publish(tw)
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
        frozen = self._us_frozen is not None
        lost = us_lost or imu_lost or frozen
        if lost:
            self._phase_t0 += dt        # en pausa no corre el timeout del giro
            self._turn_prog_t += dt
            if not self._link_paused:
                self._link_paused = True
                self._pause_detail = self.detail
                que = ' y '.join(n for n, f in (('ultrasónicos', us_lost), ('IMU', imu_lost)) if f)
                self.detail = (f'sin datos de la ESP32 ({que}): pausa' if que else
                               'ultrasónicos congelados (¿alimentación?): freno y espero')
                if que:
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
        last, self._stall_last = getattr(self, '_stall_last', None), now
        if (self._prog_t is not None and last is not None
                and (self._us_t is None or now - self._us_t > 0.25)):
            # el WiFi entrega en ráfagas: sin lecturas nuevas el frontal queda
            # congelado y "no avanza". Ese rato no cuenta (en la pista daba trabado
            # en pasillos libres justo antes de cada corte de datos).
            self._prog_t += now - last
            return False
        f = self.front
        f_ok = f is not None and f < self.front_odom_max
        d = (self._v_cmd > 0.0) - (self._v_cmd < 0.0)   # +1 adelante, -1 atrás
        if self._prog_t is None or d == 0:
            moved = True
        elif self._enc_ok():
            # Con encoders manda el avance medido. En la pista (2/12) el frontal leía fijo
            # ~0.65 m (una pared en diagonal) mientras el robot avanzaba 1 m a 0.4 m/s, y
            # lo dio por trabado.
            self._prog_enc += abs(self._denc)
            moved = self._prog_enc >= self.stall_dist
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
        elif self.ticks is not None and self._ticks_alive:
            self._prog_ticks += abs(dticks)
            moved = self._prog_ticks >= self.stall_ticks
        else:
            moved = True
        if moved:
            self._prog_t, self._prog_offset, self._prog_ticks = now, self.offset, 0.0
            self._prog_enc = 0.0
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
        if e in self.blocked:
            self.walls.add(e)                   # segunda vez: al volver tampoco se prueba
        self.blocked.add(e)
        self.detail = f'trabado ({why}): retrocedo y busco otro camino'
        self.get_logger().warn(f'celda {self.cell_xy}: {self.detail}')
        if self.reactive:
            self._avoid_next = {0}
        return self._start_nudge()

    def _start_nudge(self):
        """Destrabe: retrocede stall.backup (si no puede, avanza) y vuelve a decidir."""
        self._nudge, self._nudge_try = True, 0
        self._look_after_turn = False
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

    def _side_opening(self):
        """+1 si se abrió el costado derecho, -1 el izquierdo, 0 ninguno (3 lecturas)."""
        last = list(self._us_hist)[-3:]
        if len(last) < 3:
            return 0
        for side, i in ((1, 2), (-1, 1)):
            if all(h[i] is None or h[i] > self.side_wall for h in last):
                return side
        return 0

    def _seek_step(self):
        """Saliendo de un callejón: dobla en la primera abertura lateral, centrado."""
        side = self._side_opening()
        if not side:
            self._side_seen_at = None
            return None
        if self._side_seen_at is None or self._side_seen_at[1] != side:
            self._side_seen_at = (self.offset, side)
            return None
        if self.offset - self._side_seen_at[0] < self.seek_lead:
            return None
        self._seek_side, self._side_seen_at = False, None
        if self.offset >= self.cell / 2.0:
            prev = self.cell_xy
            self.cell_xy = step(prev, self.heading)
            self.edges.add(edge(prev, self.cell_xy))
            self.visited.add(self.cell_xy)
        self.edges.add(edge(self.cell_xy, self._neighbor(side)))
        self.offset = 0.0
        self.detail = 'salgo del callejón por la abertura del costado'
        self.get_logger().info(
            f'celda {self.cell_xy} rumbo {self.heading}: {REL_NAME[side]} ({self.detail})')
        self._begin_turn(side)
        return Twist()

    def _step_move(self, dt, dticks):
        if self._stalled(dticks):
            return self._recover(f'no avanza hace {self.stall_time:.1f} s')
        self.offset += self._dist_step(dt, dticks)
        if self._seek_side:
            tw = self._seek_step()
            if tw is not None:
                return tw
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
        if self._esp_ready():
            # rumbo, centrado, deriva del giróscopo y freno con la pared: en la ESP
            self._esp_fwd(v, lateral=True, align=True, front_stop=self.front_stop)
        else:
            tw.angular.z = self._w_out(self._steer(dt, align=True), v)
        return tw

    def _arrive(self, by_wall):
        """Llegó al centro de una celda. Devuelve None si sigue de largo por un pasillo."""
        if (by_wall and self.offset < self.cell / 2.0
                and step(self.cell_xy, self.heading) == START
                and self.mode in (NavCommand.RETURN, NavCommand.GOTO) and self.goal == START):
            # volviendo, frenó con algo adelante justo antes del INICIO: es el canasto
            # o lo que haya en la zona de inicio, no una pared (la entrada siempre está
            # abierta). Antes sacaba ese paso del mapa, se quedaba sin camino y se
            # perdía siguiendo la pared (9/12). Ya está en la zona de inicio.
            self.offset = 0.0
            self.mode = NavCommand.HOLD
            self.status = NavStatus.AT_START
            self.detail = 'en la zona de inicio (algo adelante: canasto)'
            self.get_logger().info(f'Detenido: {self.detail}')
            self._start(Phase.HOLD)
            return Twist()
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
                self.walls.add(edge(self.cell_xy, ahead))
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
        if not by_wall and self._enc_ok():
            # con encoders lo que falta (o sobra) hasta el centro se sigue midiendo: el
            # tramo que rueda por inercia al frenar se suma en SETTLE
            self.offset -= self.cell
        else:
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
        # en la dirección nueva puede haber una pared de verdad a esa distancia
        self._front_stuck_val = self._front_stuck_ref = None
        if self.reactive and not self._look_after_turn:
            # Las flechas vistas antes de doblar son de este cruce (o de este pasillo),
            # no del próximo. También al doblar siguiendo una flecha: en la pista (2/12)
            # siguió la roja a la derecha y en el cruce siguiente pegó media vuelta por
            # una azul que había quedado guardada de este cruce.
            self.react_arrows.clear()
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
        if self._turn_by_imu and self._esp_ready():
            # la ESP gira hasta el rumbo con su lazo y avisa cuando llegó
            seq = self._esp_request(esp_motion.TURN, 0.0, self._turn_goal_wrapped(),
                                    1.0 if self._turn_rel in (-1, 2) else -1.0)
            st = self._esp_state[1]
            done = int(st[0]) == seq and int(st[2]) == esp_motion.ST_DONE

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
            if self._look_after_turn:
                self._look_after_turn = False
                self._start(Phase.SETTLE)       # quieto mirando con la cámara
                return Twist()
            self._start(Phase.MOVE)
            return Twist()

        tw = Twist()
        tw.angular.z = w
        return tw

    def _turn_goal_wrapped(self):
        return math.atan2(math.sin(self._turn_goal), math.cos(self._turn_goal))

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
            if self._esp_ready():
                self._esp_request(esp_motion.VEL, tw.linear.x, tw.angular.z)   # arco a mano
        elif self._esp_ready():
            self._esp_fwd(tw.linear.x, lateral=False)
            tw.angular.z = 0.0
        return tw

    def _step_approach(self, dt, dticks):
        now = self._now()
        if self._dep:
            return self._step_deposit(dt, dticks, now)
        if self.app_mode == 'side':
            return self._step_approach_side(dt, now)
        if self.app_stop_early > 0.0:
            tw = self._approach_stop_early(now)
            if tw is not None:
                return tw
        if self.app_us and self.app_stop_early <= 0.0:
            det = self.cubes.get(self.target)
            if det is not None and now - det[0] <= self.app_fresh and (
                    self._app_cam is None or self._app_cam[0] != det[0]):
                self._app_cam = (det[0], self.offset)
            cam = None                      # lo que debería leer el frontal según la cámara
            if det is not None and self._app_cam is not None and self._app_cam[0] == det[0]:
                cam = det[1] - (self.offset - self._app_cam[1]) - self.app_us_x
            f = self.front
            if self._app_us_t0 is None and f is not None and f <= self.app_us_range \
                    and self._front_trusted():
                self._app_us_t0 = now
                self.detail = f'cubo {self.target} cerca: ajuste fino con el frontal'
                cam_txt = '' if cam is None else f', cámara {cam * 100:.1f} cm'
                self.get_logger().info(f'{self.detail} ({f * 100:.1f} cm{cam_txt})')
            if cam is not None:
                if self._app_us_t0 is None and cam <= self.app_us_target:
                    return self._approach_end(True, f'cubo {self.target} a ~{cam * 100:.0f} cm '
                                                    f'según la cámara (el frontal no lo midió)')
                if cam <= self.app_us_min - self.app_cam_margin:
                    return self._approach_end(True, f'cubo {self.target}: la cámara dice '
                                                    f'{cam * 100:.0f} cm, freno')
            if self._app_us_t0 is not None:
                self.offset += self._dist_step(dt, dticks)   # pulsos de la ESP (encoders)
                return self._step_approach_us(now)
        det = self.cubes.get(self.target)
        fresh = det is not None and now - det[0] <= self.app_fresh

        if self.app_us and fresh and det[0] != self._app_det_t:
            # apunta al cubo (no al centro del pasillo): el frontal tiene que verlo
            self._app_det_t = det[0]
            ang = math.atan2(det[2], max(det[1], 0.05))
            yaw = self._yaw_now() if self._imu_ok() else 0.0
            self._app_yaw = yaw + max(-0.6, min(0.6, ang))
        if (self.app_us and not fresh and det is not None and self._app_yaw is not None
                and (now - det[0] <= self.app_keep
                     or (det[1] <= self.app_blind_x and now - det[0] <= self.app_blind_time))):
            # Sin detección nueva: sigue derecho hacia donde lo vio. YOLO lo pierde de a
            # ratos (cámara a ~5 cuadros/s, huecos de 0.5-2 s en la pista del 2/12) y
            # antes frenaba a esperar en cada hueco. De cerca, la cámara lo pierde (queda
            # abajo del cuadro): sigue hasta que el frontal lo mida.
            self.offset += self._dist_step(dt, dticks)
            return self._app_drive(self.app_vmax, dt)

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
        if self.app_us:
            # la distancia final la da el frontal: con la cámara solo se acerca
            v = max(0.0, min(self.app_vmax, self.app_kp * max(e, 0.05)))
            return self._app_drive(v, dt)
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
        # la base del brazo compensa el corrimiento lateral
        if self._esp_ready():
            self._esp_fwd(v, lateral=v > 0.0)     # para atrás, centrarse va al revés
        else:
            tw.angular.z = self._w_out(self._steer(dt), v)
        return tw

    def _approach_stop_early(self, now):
        """Brazo manual: frena cerca del cubo (sin chocar el soporte) y espera al operador."""
        det = self.cubes.get(self.target)
        if det is not None and now - det[0] <= self.app_fresh and (
                self._app_cam is None or self._app_cam[0] != det[0]):
            self._app_cam = (det[0], self.offset)
        fronts = [h[0] for h in self._us_hist if h[0] is not None]
        fmin = min(fronts) if fronts else None
        if fmin is not None and fmin <= self.app_stop_early:
            return self._approach_end(True, f'cubo {self.target} cerca (frontal '
                                            f'{fmin * 100:.0f} cm): seguí vos')
        if det is not None and self._app_cam is not None and self._app_cam[0] == det[0]:
            x = det[1] - (self.offset - self._app_cam[1])
            if x <= self.app_stop_cam:
                return self._approach_end(True, f'cubo {self.target} a ~{x * 100:.0f} cm '
                                                f'según la cámara: seguí vos')
        return None

    def _app_drive(self, v, dt):
        """Avanza a v con el rumbo que apunta al cubo (agarre frontal)."""
        tw = Twist()
        tw.linear.x = v
        if self._app_yaw is None:
            if self._esp_ready():
                self._esp_fwd(v, lateral=True, front_stop=max(0.0, self.app_stop_early))
            else:
                tw.angular.z = self._w_out(self._steer(dt), v)
            return tw
        if self._esp_ready():
            y = self._app_yaw
            self._esp_request(esp_motion.FWD, v, math.atan2(math.sin(y), math.cos(y)),
                              max(0.0, self.app_stop_early), 0)
        elif self._imu_ok():
            err = self._app_yaw - self._yaw_now()
            tw.angular.z = self._w_out(max(-self.w_max, min(self.w_max, self.k_head * err)), v)
        return tw

    def _step_approach_side(self, dt, now):
        """Agarre de costado: el cubo a side_min..side_max del ultrasónico derecho."""
        det = self.cubes.get(self.target)
        fresh = det is not None and now - det[0] <= self.app_fresh
        tw = Twist()
        f = self.front
        self._side_odom(dt)
        if fresh:
            self._side_see_cube(det)
        if self._side_phase == 'backoff':                 # retrocede para tener lugar
            if self._side_backoff_wall:                  # por pared: hasta despegarse
                done = f is not None and f >= 0.40
            else:                                        # por el cubo: hasta tener lugar
                rel = self._side_cube_rel()
                done = rel is not None and rel[0] >= self.side_backoff_x
            if now - self._side_t > 3.0 or done:
                self._side_phase = None
            else:
                tw.linear.x = -self.v_backup
                if self._esp_ready():
                    psi = self._sf['psi']
                    self._esp_request(esp_motion.FWD, -self.v_backup,
                                      math.atan2(math.sin(psi), math.cos(psi)), 0.0, 0)
                return tw
        if self._side_phase is None:                      # 1) correrse de carril
            rel = self._side_cube_rel()
            last = det[0] if det is not None else self._phase_t0
            if rel is None or (not fresh and now - max(last, self._phase_t0) > self.side_blind):
                if rel is None and now - max(last, self._phase_t0) <= self.app_lost:
                    return tw                             # todavía no lo ubicó: espera
                return self._approach_end(False, f'perdí el cubo {self.target}')
            x_c, y_c = rel
            y_want = -(self.side_us_y + self.side_target_us + self.cube_half)
            bearing = math.degrees(math.atan2(y_c, max(x_c - 0.07, 0.05)))
            if self._side_track_pan is None or abs(bearing - self._side_track_pan) > 8.0:
                self._side_track_pan = bearing if abs(bearing) > 10.0 else 0.0
            if x_c <= self.side_handover:
                if abs(y_c - y_want) <= self.side_lane_tol:
                    self._side_phase, self._side_t = 'creep', now
                    self.detail = (f'cubo {self.target} a la derecha: avanzo hasta '
                                   f'tenerlo al costado')
                    self.get_logger().info(f'{self.detail} (adelante {x_c:.2f} m, '
                                           f'al costado {-y_c:.2f} m)')
                else:
                    # cerca pero no a la derecha (en la pista: justo adelante, iba derecho
                    # contra él): retrocede para tener lugar para correrse de carril
                    if not self._side_start_backoff(now, f'el cubo está cerca pero no a mi '
                                                         f'derecha ({-y_c:.2f} m)'):
                        return self._approach_end(False, f'no logro ponerme al costado del '
                                                         f'cubo {self.target}')
                    return tw
            if self._side_phase is None:
                if f is not None and f < self.side_front_guard and self._front_trusted():
                    if not self._side_start_backoff(now, 'pared adelante', wall=True):
                        return self._approach_end(False, f'pared adelante: no me puedo poner '
                                                         f'al costado del cubo {self.target}')
                    return tw
                v = self.app_vmax
                tw.linear.x = v
                ang = self._side_lane_angle()
                if self._esp_ready():
                    yaw = self._sf['psi'] + ang
                    self._esp_request(esp_motion.FWD, v, math.atan2(math.sin(yaw),
                                                                    math.cos(yaw)), 0.0, 0)
                else:
                    tw.angular.z = self._w_out(max(-self.w_max, min(self.w_max,
                                                                    self.k_head * ang)), v)
                return tw
        r = self.right
        if self._side_phase == 'creep':                   # 2) a pulsos con el derecho
            if now - self._side_t > self.side_timeout:
                return self._approach_end(False, f'no aparece el cubo {self.target} al costado')
            tw = self._side_creep(now)
            if tw is not None:
                return tw
            self._side_phase, self._side_t, self._side_cam_t = 'confirm', now, None
            where = '' if r is None else f' a {r * 100:.1f} cm'
            self.get_logger().info(f'cubo {self.target} al costado{where}: lo miro con la cámara')
        # 3) la cámara girada a la derecha tiene que verlo
        if not self.side_need_cam or not self._pan_alive():
            return self._approach_end(True, f'cubo {self.target} al costado')
        if self._pan_ready(self.side_cam_pan):
            if self._side_cam_t is None:
                self._side_cam_t = now
            if det is not None and det[0] >= self._side_cam_t and fresh:
                where = '' if r is None else f' ({r * 100:.1f} cm del derecho)'
                return self._approach_end(True, f'cubo {self.target} al costado{where}')
        if now - self._side_t > self.side_cam_wait + 2.0:
            return self._approach_end(False, f'no veo el cubo {self.target} con la cámara '
                                             f'a la derecha')
        return tw

    def _side_start_backoff(self, now, why, wall=False):
        if self._side_backoff_n >= self.side_backoffs:
            return False
        self._side_backoff_n += 1
        self._side_backoff_wall = wall
        self._side_phase, self._side_t = 'backoff', now
        self.get_logger().info(f'acercándome al cubo: {why}; retrocedo y me corro de carril')
        return True

    def _side_odom(self, dt):
        """Pose del robot en el marco del acercamiento (IMU + avance)."""
        yaw = self._yaw_now() if self._imu_ok() else 0.0
        enc = self._enc if self._enc_ok() else None
        if self._sf is None:
            psi = yaw
            if self.yaw_target is not None and abs(yaw - self.yaw_target) < 0.35:
                psi = self.yaw_target                    # paralelo al pasillo
            self._sf = {'psi': psi, 'px': 0.0, 'py': 0.0, 'cx': None, 'cy': None,
                        'off0': self.offset, 'e0': None if enc is None else (enc[2], enc[3])}
            return
        sf = self._sf
        if enc is not None and sf['e0'] is not None:
            # pose de la ESP (encoders + giróscopo, a 100 Hz) llevada al marco fijo
            dx, dy = enc[2] - sf['e0'][0], enc[3] - sf['e0'][1]
            c, s_ = math.cos(sf['psi']), math.sin(sf['psi'])
            sf['px'], sf['py'] = dx * c + dy * s_, -dx * s_ + dy * c
        else:
            v = self._motor_speed(self._v_cmd) * self.speed_scale
            d = yaw - sf['psi']
            sf['px'] += v * math.cos(d) * dt
            sf['py'] += v * math.sin(d) * dt
        # avance a lo largo del pasillo: para volver bien al inicio después del agarre
        if self.yaw_target is not None:
            a = sf['psi'] - self.yaw_target
            self.offset = sf['off0'] + sf['px'] * math.cos(a) - sf['py'] * math.sin(a)

    def _side_d(self):
        yaw = self._yaw_now() if self._imu_ok() else 0.0
        return yaw - self._sf['psi']

    def _side_see_cube(self, det):
        """El cubo visto por la cámara, en el marco del acercamiento (promediado)."""
        sf, d = self._sf, self._side_d()
        cx = sf['px'] + det[1] * math.cos(d) - det[2] * math.sin(d)
        cy = sf['py'] + det[1] * math.sin(d) + det[2] * math.cos(d)
        if sf['cx'] is None:
            sf['cx'], sf['cy'] = cx, cy
        else:
            sf['cx'] += 0.3 * (cx - sf['cx'])
            sf['cy'] += 0.3 * (cy - sf['cy'])

    def _side_cube_rel(self):
        """(x, y) del cubo respecto del robot (base_link), o None si no se ubicó."""
        sf = self._sf
        if sf is None or sf['cx'] is None:
            return None
        d = self._side_d()
        dx, dy = sf['cx'] - sf['px'], sf['cy'] - sf['py']
        return (dx * math.cos(d) + dy * math.sin(d), -dx * math.sin(d) + dy * math.cos(d))

    def _side_lane_angle(self):
        """Ángulo respecto de psi para ir por el carril que deja el cubo a la derecha."""
        sf = self._sf
        if sf is None or sf['cy'] is None:
            return 0.0
        y_want = -(self.side_us_y + self.side_target_us + self.cube_half)
        py_des = sf['cy'] - y_want              # el robot a la izquierda del cubo
        ang = self.side_k_lane * (py_des - sf['py'])
        return max(-self.side_max_ang, min(self.side_max_ang, ang))

    def _side_creep(self, now):
        """
        Pulsos cortos hasta que el ultrasónico derecho mida el cubo en la ventana.

        Un pulso (avanzar side_pulse s, con el rumbo fijo), frenar y esperar tres
        lecturas nuevas (la mediana del firmware), mirar el derecho. Si el cubo
        apareció al costado y un pulso lo dejó atrás, vuelve de a pulsos. Devuelve
        None cuando el derecho está en la ventana; si no, el Twist de este ciclo
        (o termina el acercamiento con falla).
        """
        p = self._side_pulse
        if p is None:
            p = self._side_pulse = {'end': None, 'mark': self._us_count, 'n': 0, 'dir': 1,
                                    'near': False, 'flips': 0,
                                    'yaw': self._yaw_now() if self._imu_ok() else None}
        tw = Twist()
        if p['end'] is not None:                          # pulso en curso
            if now < p['end']:
                v = 0.05 * p['dir']
                tw.linear.x = v
                if self._esp_ready() and p['yaw'] is not None:
                    yaw = math.atan2(math.sin(p['yaw']), math.cos(p['yaw']))
                    self._esp_request(esp_motion.FWD, v, yaw, 0.0, 0)
                return tw
            p['end'], p['mark'] = None, self._us_count    # frena: lecturas nuevas
            return tw
        if self._us_count - p['mark'] < 3:
            return tw                                     # esperando lecturas nuevas
        r, f = self.right, self.front
        if r is not None and self.side_min <= r <= self.side_max:
            return None
        near = r is not None and r <= self.side_max + 0.03
        if p['near'] and not near and p['flips'] < 4:
            p['dir'], p['flips'] = -p['dir'], p['flips'] + 1    # lo pasó: vuelve
        p['near'] = p['near'] or near
        if p['dir'] > 0 and f is not None and f < self.side_front_min:
            return self._approach_end(False, f'pared adelante sin ver el cubo {self.target} '
                                             f'al costado')
        if p['n'] >= self.side_max_pulses:
            return self._approach_end(False, f'no aparece el cubo {self.target} al costado')
        p['n'] += 1
        p['end'] = now + self.side_pulse
        if self._sf is not None:
            # paralelo, corrigiendo el carril (antes: el rumbo con que llegó)
            p['yaw'] = self._sf['psi'] + (self._side_lane_angle() if p['dir'] > 0 else 0.0)
        return tw

    def _step_approach_us(self, now):
        """Ajuste fino: el frontal entre us_min y us_max (postura de agarre fija)."""
        if self._dep:
            what, target = f'el canasto {self.target}', self.dep_us_target
            lo, hi = self.dep_us_min, self.dep_us_max
        else:
            what, target = f'el cubo {self.target}', self.app_us_target
            lo, hi = self.app_us_min, self.app_us_max
        f = self.front
        if now - self._app_us_t0 > self.app_us_timeout:
            if f is not None and lo - 0.01 <= f <= hi + 0.01:
                return self._approach_end(True, f'{what} a {f * 100:.1f} cm '
                                                f'(casi en la ventana, se acabó el tiempo)')
            return self._approach_end(False, f'no pude dejar {what} a '
                                             f'{lo * 100:.1f}-{hi * 100:.1f} cm del frontal')
        if self._esp_alive():
            # la ESP avanza a pulsos y frena en la ventana
            seq = self._esp_request(esp_motion.APPROACH, target, lo, hi)
            st = self._esp_state[1]
            if int(st[0]) == seq and int(st[2]) == esp_motion.ST_DONE:
                where = '' if f is None else f' a {f * 100:.1f} cm'
                return self._approach_end(True, f'{what}{where} del frontal')
            return Twist()
        # sin la ESP nueva: despacio y frena en la ventana (puede pasarse un poco)
        tw = Twist()
        if f is None or not self._front_trusted():
            return tw
        if lo <= f <= hi:
            return self._approach_end(True, f'{what} a {f * 100:.1f} cm del frontal')
        tw.linear.x = 0.05 if f > target else -0.05
        return tw

    def _step_deposit(self, dt, dticks, now):
        """Hasta el canasto de self.target: cámara para apuntar, frontal para frenar."""
        self.offset += self._dist_step(dt, dticks)
        det = self.deposits.get(self.target)
        if det is not None and now - det[0] <= self.dep_fresh and (
                self._dep_cam is None or self._dep_cam[0] != det[0]):
            self._dep_cam = (det[0], det[1], self.offset)
        cam = None                          # lo que debería leer el frontal según la cámara
        if self._dep_cam is not None:
            cam = self._dep_cam[1] - (self.offset - self._dep_cam[2]) - self.dep_us_x
        f = self.front
        if self._app_us_t0 is None and f is not None and f <= self.dep_us_range \
                and self._front_trusted():
            self._app_us_t0 = now
            self.detail = f'canasto {self.target} cerca: ajuste fino con el frontal'
            cam_txt = '' if cam is None else f', cámara {cam * 100:.1f} cm'
            self.get_logger().info(f'{self.detail} ({f * 100:.1f} cm{cam_txt})')
        if cam is not None:
            if self._app_us_t0 is None and cam <= self.dep_us_target:
                return self._approach_end(True, f'canasto {self.target} a ~{cam * 100:.0f} cm '
                                                f'según la cámara (el frontal no lo midió)')
            if cam <= self.dep_us_min - self.dep_cam_margin:
                return self._approach_end(True, f'canasto {self.target}: la cámara dice '
                                                f'{cam * 100:.0f} cm, freno')
        if self._app_us_t0 is not None:
            return self._step_approach_us(now)
        if now - self._phase_t0 > self.dep_timeout:
            return self._approach_end(False, f'no llegué al canasto {self.target} (tiempo)')
        if self.offset > self.dep_max_dist:
            return self._approach_end(False, f'avancé {self.offset:.2f} m y el frontal no ve '
                                             f'el canasto {self.target}')
        if det is not None and now - det[0] <= self.dep_fresh and det[0] != self._app_det_t:
            self._app_det_t = det[0]
            ang = math.atan2(det[2], max(det[1], 0.05))
            yaw = self._yaw_now() if self._imu_ok() else 0.0
            self._app_yaw = yaw + max(-0.6, min(0.6, ang))
        if self._app_yaw is None:
            if now - self._phase_t0 > self.dep_wait:
                return self._approach_end(False, f'no veo el canasto {self.target}')
            return Twist()                  # espera una detección
        return self._app_drive(self.dep_speed, dt)

    def _approach_end(self, ok, detail):
        # El acercamiento pudo pasar a otra celda: se lleva la cuenta a la celda donde
        # quedó (si no, al volver con el cubo retrocedía hasta el centro de la celda
        # donde empezó y el mapa quedaba corrido). Al canasto no: sale del laberinto y
        # el RETURN siguiente retrocede todo el offset hasta donde estaba.
        while not self._dep and self.offset > self.cell / 2.0:
            prev, self.cell_xy = self.cell_xy, step(self.cell_xy, self.heading)
            self.edges.add(edge(prev, self.cell_xy))
            self.visited.add(self.cell_xy)
            self.offset -= self.cell
        while not self._dep and self.offset < -self.cell / 2.0:
            prev, self.cell_xy = self.cell_xy, step(self.cell_xy, (self.heading + 2) % 4)
            self.edges.add(edge(prev, self.cell_xy))
            self.visited.add(self.cell_xy)
            self.offset += self.cell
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

    def _anchor_score(self, cell, obs, back=None):
        """
        (contradicciones, coincidencias) entre lo que se ve y lo que el mapa sabe de cell.

        back: rumbo por el que se acaba de entrar a cell. Ese paso se agregó al llegar,
        así que se mira si el mapa ya lo había visto cerrado (no pudo venir por ahí).
        """
        bad = good = 0
        for h, is_open in obs.items():
            e = edge(cell, step(cell, h))
            if h == back and e in self.walls:
                known = False
            elif e in self.edges:
                known = True
            elif e in self.walls:
                known = False
            else:
                continue                        # el mapa no sabe nada de ese lado
            if known == is_open:
                good += 1
            else:
                bad += 1
        return bad, good

    def _anchor(self, obs):
        """Reubica el robot en una celda vecina conocida si lo que ve coincide con ella."""
        cur = self.cell_xy
        fresh = (self._visits or {}).get(cur, 0) <= 1
        bad, _ = self._anchor_score(cur, obs, back=(self.heading + 2) % 4)
        # celda nueva: el mapa sabe poco de ella; alcanza con una contradicción si una
        # vecina conocida coincide en los 4 lados
        need_bad, need_good = (1, 4) if fresh else (self.anchor_min_bad,
                                                    self.anchor_min_good)
        if bad < need_bad:
            return
        trail = getattr(self, '_trail', [])
        prev = trail[-2] if len(trail) >= 2 and trail[-1] == cur else None
        # el paso por el que "entró" a una celda nueva lo puso la suposición que se está
        # revisando: no cuenta para juzgar a las vecinas
        arrival = edge(prev, cur) if fresh and prev is not None else None
        had = arrival in self.edges
        self.edges.discard(arrival)
        cands = []
        for h in range(4):
            c = step(cur, h)
            if c not in self.visited or c == START or c in self.outside:
                continue
            if fresh and h % 2 != self.heading % 2:
                # celda nueva: el error de los encoders es de avance (una celda de más o
                # de menos), no de costado. Una vecina de costado es un pasillo paralelo
                # que se parece: 4/12 (azul) lo pasó de (-4,2) a (-3,2), el pasillo de al
                # lado, y desde ahí el mapa y la vuelta quedaron corridos una celda
                continue
            b, g = self._anchor_score(c, obs)
            if b == 0 and g >= need_good:
                cands.append((g, c))
        if had:
            self.edges.add(arrival)
        cands.sort(reverse=True)
        if not cands or (len(cands) > 1 and cands[1][0] == cands[0][0]):
            return                              # nada claro (o empate): no se toca
        new = cands[0][1]
        if fresh:
            # la celda equivocada recién se "descubrió": se borra del mapa
            self.visited.discard(cur)
            if prev is not None:
                self.edges.discard(edge(prev, cur))
        if trail and trail[-1] == cur:
            trail.pop()
        # reenganchar el rastro: se corta después de la última celda vecina de la nueva
        # (al doblar, el error de avance de antes aparece de costado: la nueva no es
        # vecina de la anterior y el rastro empezaba de cero, sin llegar al inicio)
        for i in range(len(trail) - 1, -1, -1):
            c = trail[i]
            if c == new or (c[0] - new[0], c[1] - new[1]) in DXY:
                del trail[i + 1:]
                break
        self.cell_xy = new
        self.visited.add(new)
        self.edges.add(edge(new, step(new, self.heading + 2)))   # por ahí llegó
        self._anchors += 1
        self.detail = f'anclaje: estaba en {new}, no en {cur} (lo que veo coincide con el mapa)'
        self.get_logger().warn(self.detail)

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
        if (self.anchor and not at_start
                and self.mode in (NavCommand.EXPLORE, NavCommand.RETURN, NavCommand.GOTO)):
            obs = {(self.heading + 2) % 4: True}        # por atrás vino: abierto
            for rel, d in ((0, front), (1, right), (-1, left)):
                if d is not None:
                    obs[(self.heading + rel) % 4] = rel in opened
            self._anchor(obs)
        if self.map_once and not at_start:
            cell = self.cell_xy
            visit = (self._visits or {}).get(cell, 0)
            seen = getattr(self, '_sensed', {})
            if cell in seen and seen[cell] < visit:
                # celda ya mapeada en otra pasada: manda el mapa en los lados que sabe
                merged = []
                for rel in (0, 1, -1):
                    e = edge(cell, self._neighbor(rel))
                    if e in self.edges:
                        is_open = True
                    elif e in self.walls or e in self.blocked:
                        is_open = False
                    else:
                        is_open = rel in opened          # el mapa no sabe: sensores
                    if is_open:
                        merged.append(rel)
                if merged != opened:
                    self.get_logger().info(
                        f'celda {cell} ya mapeada: uso el mapa {merged} '
                        f'(los sensores ven {opened})')
                opened = merged
            seen[cell] = visit
            self._sensed = seen
        if (self.reactive and at_start and not inside_start and self.heading == 0
                and 0 not in opened):
            # afuera frente a la entrada: la entrada está abierta por definición
            # (con el frontal entre 30 y 45 cm daba "sin salida" y media vuelta)
            opened.insert(0, 0)
        if not at_start:
            for rel in (0, 1, -1):
                e = edge(self.cell_xy, self._neighbor(rel))
                if rel in opened:
                    self.walls.discard(e)
                else:
                    self.walls.add(e)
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
        self.walls = set()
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
        if goal == START and self.return_trail:
            prev = self._trail_next()
            if prev is not None:
                # volver por donde vino: solo pasos que el robot ya recorrió (el BFS
                # puede tomar un atajo por un paso que una lectura falsa abrió)
                self._lost_return = False
                self.status = NavStatus.RETURNING
                self.detail = f'vuelvo por donde vine ({len(self._trail) - 1} celdas)'
                return self._rel_to(prev)
        route = self._bfs(cell, lambda c: c == goal)
        if not route:
            route = self._bfs(cell, lambda c: c == goal, self._hopeful_neighbors)
        if not route and goal == START and self.return_wall_follow:
            return self._wall_follow_home()
        if not route:
            self.mode = NavCommand.HOLD
            self.status = NavStatus.NO_ROUTE
            self.detail = f'no conozco un camino a {goal}'
            return None
        self._lost_return = False
        self.status = NavStatus.RETURNING if goal == START else NavStatus.GOING
        self.detail = f'hacia {goal} ({len(route) - 1} celdas)'
        return self._rel_to(route[1])

    def _wall_follow_home(self):
        """
        Volver al inicio sin camino en el mapa (se perdió: celda o rumbo corridos).

        La zona de inicio está afuera, frente a la entrada del laberinto. Siguiendo
        siempre la misma pared (regla de la mano) se recorre el borde del laberinto y
        se termina saliendo por la entrada, sin depender del mapa. Al salir (los dos
        laterales abiertos, _looks_outside) se da por llegado. Si vuelve a la misma
        celda con el mismo rumbo, está rodeando una isla: cambia de mano.
        """
        if not self._lost_return:
            self._lost_return = True
            self.loop_seen.clear()
            self.get_logger().warn('volver: el mapa no tiene camino al inicio; sigo la pared '
                                   '(mano derecha) hasta salir del laberinto')
        opened = list(self._last_opened)
        junction = len(opened) >= 2 or 0 not in opened
        key = (self.cell_xy, self.heading)
        if junction and key in self.loop_seen:
            self.hand_now = 'left' if self.hand_now == 'right' else 'right'
            self.loop_seen.clear()
            self.get_logger().warn('volviendo: paso de nuevo por el mismo lugar (isla); '
                                   'cambio de mano')
        if junction:
            self.loop_seen.add(key)
        self.status = NavStatus.RETURNING
        rel = self._hand_choice(opened)
        self.detail = f'sin camino en el mapa: vuelvo siguiendo la pared ({self.detail})'
        return rel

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
        if (self._look is not None and self.mode == NavCommand.EXPLORE
                and self._look.get('pan_dir') is None
                and self._now() - self._phase_t0 < self.settle_time + self.look_time):
            return                      # mirando un pasillo: que la cámara vea flechas
        if self.mode == NavCommand.EXPLORE and self._pan_look_step():
            return                      # mirando un pasillo con la cámara girada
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
        if (self.mode == NavCommand.RETURN and self._lost_return
                and self._looks_outside()):
            # volvía siguiendo la pared sin mapa: salió del laberinto = zona de inicio
            self._lost_return = False
            self.cell_xy, self.offset = START, 0.0
            self.mode = NavCommand.HOLD
            self.status = NavStatus.AT_START
            self.detail = 'en la zona de inicio (salí siguiendo la pared)'
            self.get_logger().info(f'Detenido: {self.detail}')
            self._start(Phase.HOLD)
            return
        if (self.mode in (NavCommand.EXPLORE, NavCommand.RETURN, NavCommand.GOTO)
                and self.cell_xy != START and self._looks_outside()):
            self._leave_outside()
            return
        f = self.front
        key = (self.cell_xy, self.heading)
        if (self.mode in (NavCommand.EXPLORE, NavCommand.RETURN, NavCommand.GOTO)
                and self.cell_xy != START                 # el inicio tiene su lógica
                and f is not None and self._front_trusted() and key != self._wall_app_key
                and self.front_stop + self.wall_approach_tol < f < self.front_wall):
            self._wall_app_key = key
            self.detail = (f'pared adelante a {f:.2f} m: me acerco para ver bien los '
                           f'costados antes de decidir')
            self.get_logger().info(f'celda {self.cell_xy}: {self.detail}')
            self.offset = 0.0
            self._front_prev = None
            self._side_prev = [None, None]
            self._start(Phase.MOVE)
            return
        opened = self._sense_cell()
        rel = self._choose()
        if rel == WAIT:
            return                      # empezó a mirar con la cámara: sigue en SETTLE
        self._execute(rel, opened)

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
            if self.vision:
                return self._decide_vision()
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

        # Sin color fijado todavía (la misión lo fija con la primera flecha): se sigue
        # la última flecha vista de cualquier color, la misma que va a elegir la misión.
        for color, a in self._arrows_to_follow():
            rel = self._follow_arrow(color, a, opened)
            if rel is not None:
                if rel != 0:
                    self.loop_seen.clear()
                return rel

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

    def _arrow_same_view(self, a):
        """El robot mira para el mismo lado que cuando vio la flecha."""
        return len(a) < 4 or a[3] == self.heading

    def _arrow_ahead(self, a):
        """La flecha está adelante, en este pasillo (y la vio mirando para este lado)."""
        return self._arrow_same_view(a) and (a[2] is None or abs(a[2]) <= self.arrow_ahead_y)

    def _arrows_to_follow(self):
        """
        Flechas a probar, en orden: [(color, flecha), ...].

        Primero la del color buscado (sin color fijado, todas, la más reciente primero).
        Después (arrows.follow_other) las de otro color que falte entregar, con posición
        en el mapa: si la del color buscado no aplica a este cruce, antes de la regla de
        la mano se prueba con las otras (en la pista se ignoraba la roja y no se miraba
        la verde que apuntaba a la salida).
        """
        now = self._now()
        for c in [c for c, v in self.react_arrows.items() if now - v[0] > self.arrow_timeout]:
            self.react_arrows.pop(c)
        color = self.target
        out = []
        if color and color in self.react_arrows:
            out.append((color, self.react_arrows[color]))
        if color and not self.arrow_follow_other:
            return out
        others = [c for c in self.react_arrows
                  if c != color and (self.colors_left is None or c in self.colors_left)
                  and (not color or self._arrow_where(self.react_arrows[c])[0]
                       in ('here', 'ahead'))]
        others.sort(key=lambda k: -self.react_arrows[k][0])
        return out + [(c, self.react_arrows[c]) for c in others]

    def _follow_arrow(self, color, a, opened):
        """
        Qué hacer con la flecha a en este cruce: el rel a seguir, o None (no aplica).

        Con posición en el mapa: si es de una pared más adelante sigue derecho; si es de
        este cruce, va hacia donde apunta. Sin posición, la regla de antes (a la vista
        en este pasillo: hasta su pared; con pared adelante: doblar).
        """
        other = '' if color == self.target or not self.target else \
            f' (no veo flechas {self.target})'
        rel_arrow = {0: 0, 1: 1, 2: 2, 3: -1}[(a[1] - self.heading) % 4]
        where, along = self._arrow_where(a)
        if where == 'behind':
            self.react_arrows.pop(color, None)
            return None
        if where == 'ahead' and 0 in opened:
            self.detail = f'sigo hasta la flecha {color}, {along:.1f} m adelante{other}'
            return 0
        if where is not None:               # de este cruce (o adelante con pared: es esa)
            if rel_arrow in opened or rel_arrow == 2 or self._side_maybe_open(rel_arrow):
                self.react_arrows.pop(color, None)
                self.detail = f'flecha {color}{other}'
                return rel_arrow
            if 0 in opened:
                # apunta a un costado cerrado: la posición medida estaba corta, la
                # flecha es del próximo cruce
                self.detail = f'la flecha {color} es de más adelante: sigo{other}'
                return 0
            if where == 'ahead':
                return None         # se ve más lejos que esta pared: no es de acá
            self.get_logger().warn(f'la flecha {color} apunta a una pared: la ignoro')
            self.react_arrows.pop(color, None)
            return None
        # sin posición
        if 0 in opened and self._arrow_ahead(a):
            self.detail = f'sigo hasta la pared de la flecha {color}{other}'
            return 0
        if 0 in opened and not self._arrow_same_view(a):
            # La vio antes de girar (p. ej. al mirar un pasillo): "adelante" era otro
            # rumbo. Se va directo hacia donde apunta.
            if rel_arrow in opened or rel_arrow == 2:
                self.react_arrows.pop(color, None)
                self.detail = f'flecha {color} (vista antes de girar){other}'
                return rel_arrow
            return None
        if 0 not in opened:
            self.react_arrows.pop(color, None)
            if rel_arrow in opened or rel_arrow == 2 or self._side_maybe_open(rel_arrow):
                self.detail = f'flecha {color}{other}'
                return rel_arrow
            self.get_logger().warn(f'la flecha {color} apunta a una pared: la ignoro')
        return None

    def _vision_seen(self, opened):
        """Cubo buscado o flecha a la vista: el rel a seguir, o None."""
        now = self._now()
        det = self.cubes.get(self.target)
        if det is not None and now - det[0] <= 1.0 and det[1] < 1.2:
            side = -1 if det[2] > 0.2 else (1 if det[2] < -0.2 else 0)   # y > 0: izquierda
            if side in opened:
                self.detail = f'hacia el cubo {self.target}'
                return side
        for color, a in self._arrows_to_follow():
            rel = self._follow_arrow(color, a, opened)
            if rel is not None:
                return rel
        return None

    def _side_maybe_open(self, rel):
        """
        El costado rel (1 derecha, -1 izquierda) no tiene una pared pegada.

        En la pista una flecha a la derecha se ignoraba ("apunta a una pared") porque el
        lateral leía 0.57 m con el umbral de abertura en 0.60: si la flecha lo dice y
        no hay pared cerca, se le cree a la flecha.
        """
        if rel not in (1, -1):
            return False
        d = self._us_median(2 if rel == 1 else 1)
        if d is not None and d > self.arrow_trust_side:
            self.get_logger().info(f'la flecha indica {REL_NAME[rel]} y ese lado lee '
                                   f'{d:.2f} m: le creo a la flecha')
            return True
        return False

    def _decide_vision(self):
        """
        Primero la cámara (decision.strategy: vision).

            1. el cubo buscado o una flecha a la vista: seguirla (como reactive)
            2. en un cruce sin nada a la vista: girar a mirar cada pasillo lateral
               abierto (quieto look_time s) por si hay una flecha o el cubo
            3. nada en ningún lado: el paso por el que menos salió de esta celda
               (Trémaux: no repite el mismo camino), prefiriendo seguir derecho;
               el de atrás (por donde vino) solo si no queda otro
        """
        self.status = NavStatus.EXPLORING
        opened = [r for r in self._last_opened if r not in self._avoid_next]
        self._avoid_next = set()

        lk = self._look
        if lk is not None and lk['cell'] != self.cell_xy:
            lk = self._look = None
        if lk is not None and lk.get('found') is not None:
            # con la cámara girada se vio una flecha en ese pasillo: entrar y seguirla
            # hasta su pared (como si se hubiera girado el robot a mirarla)
            d, color = lk['found']
            self._look = None
            rel = {0: 0, 1: 1, 2: 2, 3: -1}[(d - self.heading) % 4]
            a = self.react_arrows.get(color)
            if a is not None:   # al doblar hacia ese pasillo, la flecha queda adelante
                self.react_arrows[color] = ((a[0], a[1], 0.0, (self.heading + rel) % 4)
                                            + tuple(a[4:6]))
            self._look_after_turn = True    # no borrar la flecha al girar
            self.detail = f'flecha {color} en el pasillo de la {REL_NAME[rel]}'
            return rel
        rel = self._vision_seen(opened)
        if rel is not None:
            self._look = None
            return rel

        if not self.look_sides:
            # sin flechas: regla de la mano (derecha, recto, izquierda, media vuelta)
            self._look = None
            rel = self._hand_choice(opened)
            if rel in (1, -1) or (rel == 0 and len(opened) > 1):
                self.detail = f'sin flechas: {self.detail}'
            return rel

        if lk is None:
            junction = len(opened) >= 2 or 0 not in opened
            if not junction:
                self.detail = 'sigo derecho'
                return 0
            absd = [(self.heading + r) % 4 for r in opened]
            lk = self._look = {
                'cell': self.cell_xy, 'start': self.heading,
                'back': (self.heading + 2) % 4, 'opts': absd,
                # la cámara ya mira adelante: se miran los costados abiertos
                # (los que ya recorrió desde esta celda no hace falta mirarlos)
                'todo': [d for d in absd if d != self.heading
                         and not self.taken.get((self.cell_xy, d))],
            }
        else:
            lk['todo'] = [d for d in lk['todo'] if d != self.heading]

        if lk['todo']:
            d = lk['todo'][0]
            rel = {0: 0, 1: 1, 2: 2, 3: -1}[(d - self.heading) % 4]
            pan_deg = max(self.pan_min, min(self.pan_max, -rel * self.pan_look_deg))
            reach = abs(pan_deg) >= 90.0 - self.pan_arrow_tol and lk.get('robot_look') != d
            if rel in (1, -1) and self._pan_usable() and reach:
                # girar la cámara, no el robot (+ = izquierda)
                lk.update(pan_dir=d, pan_deg=pan_deg,
                          pan_t0=self._now(), pan_seen_t=None)
                self._set_pan(lk['pan_deg'])
                self.detail = f'giro la cámara a mirar el pasillo de la {REL_NAME[rel]}'
                self.get_logger().info(f'celda {self.cell_xy}: {self.detail}')
                return WAIT
            lk['todo'].pop(0)
            self._look_after_turn = True
            self.detail = 'miro el pasillo por si hay una flecha'
            return rel

        # nada a la vista en ningún pasillo: regla de la mano (decision.hand; derecha =
        # derecha, derecho, izquierda; con straight_first, derecho primero). Entre los
        # pasos que menos usó desde este cruce: así no da vueltas para siempre alrededor
        # de una isla (la primera vez dobla a la derecha; si ya salió por ahí, prueba otro)
        opts = lk['opts'] or [lk['back']]
        start = lk['start']
        hand = 1 if self.hand_now == 'right' else -1
        order = [0, hand, -hand] if self.straight_first else [hand, 0, -hand]
        pref = {(start + r) % 4: i for i, r in enumerate(order)}
        pref[lk['back']] = 3

        def cost(d):
            used = self.taken.get((self.cell_xy, d), 0)
            if step(self.cell_xy, d) == START:
                used += 100                     # salir por la entrada: solo si no queda otra
            # a igual uso manda la mano, desde el rumbo con que llegó al cruce (antes
            # ganaba el pasillo que tenía enfrente: como el izquierdo se mira girando el
            # robot, terminaba doblando siempre a la izquierda)
            return (used, pref[d])
        best = min(opts, key=cost)
        self._look = None
        n = self.taken.get((self.cell_xy, best), 0)
        mano = 'mano derecha' if hand > 0 else 'mano izquierda'
        self.detail = (f'sin flechas: {mano}' if not n
                       else f'sin flechas: {mano}, el paso menos usado ({n} veces)')
        if not lk['opts']:
            self.detail = 'sin salida: media vuelta'
        return {0: 0, 1: 1, 2: 2, 3: -1}[(best - self.heading) % 4]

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
        # Callejón sin salida: la abertura por la que entró está atrás. Si al volver
        # la odometría frena antes o después de ella, los laterales no la ven y daba
        # media vuelta entre dos paredes una y otra vez (en la pista, 11 veces).
        self._seek_side = (self.reactive and rel == 2 and not opened
                           and self.cell_xy != START)
        self._side_seen_at = None
        if self.vision and not self._look_after_turn:
            self._look = None
            k = (self.cell_xy, (self.heading + rel) % 4)
            self.taken[k] = self.taken.get(k, 0) + 1
        if rel == 0:
            if not self._enc_ok():
                self.offset = 0.0           # con encoders el avance medido sigue valiendo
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
