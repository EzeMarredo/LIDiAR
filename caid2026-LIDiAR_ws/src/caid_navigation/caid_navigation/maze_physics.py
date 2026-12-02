"""
Física simplificada del Armadillo en un laberinto de grilla (sin ROS).

La usan el nodo sim_robot (para ver la navegación en RViz sin el robot) y los
tests de navegación en lazo cerrado. Modela lo que hace difícil la navegación real:

  - Motores: la velocidad real no es la pedida (la miden los encoders), tarda en
    llegar (inercia) y el skid-steer gira menos de lo que se le pide (patina).
    Además un lado empuja un poco más que el otro: si nadie corrige, el robot se tuerce.
  - IMU: como el firmware de esp32_main (imu.c). El sesgo real del giróscopo
    cambia de a poco (temperatura). El firmware lo reestima cada vez que el
    robot está quieto (sin comandos hace 0,3 s y casi sin giro) y no integra
    quieto; en movimiento integra con el sesgo que le quedó, salvo giros
    menores a la banda muerta de 0,3 °/s. Rumbo envuelto en ±180° a 20 Hz, con
    retardo. imu_zupt=False: sin reestimar (como estaba el firmware antes).
  - Ultrasónicos HC-SR04: cono de ±8°, sin eco si la pared está muy oblicua
    (reflexión especular), ruido, 10 Hz y retardo. Como el firmware: filtro de
    saltos (un salto vale si la lectura siguiente lo confirma) y mediana de 3.
    crosstalk > 0: con esa probabilidad un sensor mide el eco de otro (TRIG
    compartido; en la pista el derecho alternaba con lo que medía el izquierdo).
  - Control de la ESP (esp_motion, = motion.c): run_esp() lo corre con los datos
    del firmware (sin el retardo del WiFi) y sus salidas mueven los motores.

Coordenadas: x, y en metros; centro de la celda (i, j) = (i * cell, j * cell).
yaw = 0 apunta a +x, positivo antihorario. Rumbo 0 del laberinto = +y (yaw = 90°).
Medidas por defecto: grilla de 40 cm con paredes de 2 cm (38 cm de pasillo libre)
y ultrasónicos laterales separados 20 cm, como en caid_params.yaml.
"""

from collections import deque
import math
import random

STEP = ((0, 1), (1, 0), (0, -1), (-1, 0))       # rumbo 0..3 -> paso (como navigation_node)

# Laberinto de prueba (rumbo 0 = +y; la celda (0, 0) es la zona de inicio, afuera).
# Tiene un lazo por arriba: la regla de "seguir la pared" no lo recorre entero.
DEFAULT_MAZE = [
    ((0, 0), (0, 1)), ((0, 1), (0, 2)), ((0, 2), (0, 3)),
    ((-1, 3), (0, 3)), ((0, 3), (1, 3)), ((1, 3), (2, 3)), ((-2, 3), (-1, 3)),
    ((-1, 3), (-1, 2)), ((-2, 2), (-1, 2)), ((-2, 2), (-2, 1)),
    ((2, 3), (2, 2)), ((2, 2), (2, 1)),
    ((1, 3), (1, 4)), ((0, 4), (1, 4)), ((1, 4), (1, 5)), ((1, 5), (2, 5)), ((2, 5), (2, 4)),
    ((-2, 3), (-2, 4)), ((-2, 4), (-2, 5)), ((-2, 5), (-1, 5)), ((-1, 5), (0, 5)),
    ((0, 5), (0, 4)),
]


# Laberinto de 8 x 8 celdas (3.2 x 3.2 m) para armar en la vida real: 3 lazos,
# 8 callejones, 2 cruces de 4 vías y un pasillo recto de 7 celdas. Plano para
# construirlo: docs/laberinto_8x8.pdf. Celdas de -3 a 4 en x y de 1 a 8 en y.
MAZE_8X8 = [
    ((0, 0), (0, 1)), ((-3, 1), (-3, 2)), ((-3, 2), (-3, 3)), ((-3, 3), (-3, 4)),
    ((-3, 4), (-3, 5)), ((-3, 4), (-2, 4)), ((-3, 5), (-2, 5)), ((-3, 6), (-3, 7)),
    ((-3, 7), (-3, 8)), ((-3, 7), (-2, 7)), ((-3, 8), (-2, 8)), ((-2, 1), (-2, 2)),
    ((-2, 1), (-1, 1)), ((-2, 2), (-2, 3)), ((-2, 3), (-2, 4)), ((-2, 5), (-2, 6)),
    ((-2, 6), (-2, 7)), ((-2, 8), (-1, 8)), ((-1, 1), (0, 1)), ((-1, 2), (-1, 3)),
    ((-1, 3), (-1, 4)), ((-1, 3), (0, 3)), ((-1, 4), (-1, 5)), ((-1, 6), (-1, 7)),
    ((-1, 6), (0, 6)), ((-1, 7), (-1, 8)), ((0, 1), (1, 1)), ((0, 2), (0, 3)), ((0, 2), (1, 2)),
    ((0, 4), (0, 5)), ((0, 4), (1, 4)), ((0, 5), (1, 5)), ((0, 6), (1, 6)), ((0, 7), (0, 8)),
    ((0, 8), (1, 8)), ((1, 1), (1, 2)), ((1, 1), (2, 1)), ((1, 2), (1, 3)), ((1, 2), (2, 2)),
    ((1, 3), (1, 4)), ((1, 5), (2, 5)), ((1, 6), (1, 7)), ((1, 7), (2, 7)), ((1, 8), (2, 8)),
    ((2, 1), (3, 1)), ((2, 2), (2, 3)), ((2, 2), (3, 2)), ((2, 3), (2, 4)), ((2, 3), (3, 3)),
    ((2, 4), (2, 5)), ((2, 4), (3, 4)), ((2, 5), (2, 6)), ((2, 5), (3, 5)), ((2, 7), (3, 7)),
    ((2, 8), (3, 8)), ((3, 1), (4, 1)), ((3, 3), (4, 3)), ((3, 4), (4, 4)), ((3, 6), (3, 7)),
    ((3, 6), (4, 6)), ((3, 8), (4, 8)), ((4, 1), (4, 2)), ((4, 2), (4, 3)), ((4, 4), (4, 5)),
    ((4, 5), (4, 6)), ((4, 6), (4, 7)), ((4, 7), (4, 8)),
]


def imu_msg(yaw, rate):
    """sensor_msgs/Imu como el del firmware: solo rumbo (z, w) y giro en z."""
    from sensor_msgs.msg import Imu
    m = Imu()
    m.orientation.z = math.sin(yaw / 2.0)
    m.orientation.w = math.cos(yaw / 2.0)
    m.angular_velocity.z = rate
    return m


MAZES = {'default': DEFAULT_MAZE, '8x8': MAZE_8X8}


class Maze:
    """Laberinto de celdas con pasos abiertos entre celdas vecinas."""

    def __init__(self, passages, cell=0.40, start=(0, 0), wall=0.02):
        self.cell = cell
        self.wall = wall                        # espesor de pared [m]
        self.start = start
        self.open = {frozenset(p) for p in passages}
        self.cells = set()
        for a, b in passages:
            self.cells.update((a, b))
        self.walls = self._build_walls()

    def is_open(self, a, b):
        return frozenset((a, b)) in self.open

    def _build_walls(self):
        """Caras de pared ((x1, y1), (x2, y2)) en los bordes de celda cerrados."""
        c, segs = self.cell, set()
        h = self.wall / 2.0                     # cada pared se ve desde su cara, no del eje
        for cell in self.cells:
            if cell == self.start:                 # el inicio está afuera: sin paredes
                continue
            cx, cy = cell[0] * c, cell[1] * c
            for dx, dy in STEP:
                n = (cell[0] + dx, cell[1] + dy)
                if self.is_open(cell, n):
                    continue
                if dx == 0:
                    y = round(cy + dy * (c / 2.0 - h), 6)
                    seg = ((round(cx - c / 2, 6), y), (round(cx + c / 2, 6), y))
                else:
                    x = round(cx + dx * (c / 2.0 - h), 6)
                    seg = ((x, round(cy - c / 2, 6)), (x, round(cy + c / 2, 6)))
                segs.add(seg)
        return sorted(segs)


def ray_hit(px, py, ang, seg, max_range):
    """Distancia del rayo (px, py, ang) al segmento, o None. También el coseno de incidencia."""
    (x1, y1), (x2, y2) = seg
    dx, dy = math.cos(ang), math.sin(ang)
    ex, ey = x2 - x1, y2 - y1
    den = dx * ey - dy * ex
    if abs(den) < 1e-12:
        return None
    t = ((x1 - px) * ey - (y1 - py) * ex) / den
    u = ((x1 - px) * dy - (y1 - py) * dx) / den
    if t <= 0.0 or t > max_range or u < 0.0 or u > 1.0:
        return None
    # coseno entre el rayo y la normal de la pared
    seg_len = math.hypot(ex, ey)
    cos_inc = abs(dx * (-ey) + dy * ex) / seg_len
    return t, cos_inc


class Robot:
    """Estado y parámetros físicos del robot simulado."""

    def __init__(self, maze, seed=0, speed_gain=0.85, turn_gain=0.70, drift=0.10,
                 imu_bias_dps=0.3, imu_noise_dps=0.2, imu_latency=0.03,
                 us_latency=0.05, us_noise=0.003, imu=True, imu_zupt=True, crosstalk=0.0,
                 encoders=True, enc_gain=1.0, enc_fl_loss=0.7, enc_rl_mult=2):
        self.maze = maze
        self.rnd = random.Random(seed)
        self.x, self.y = maze.start[0] * maze.cell, maze.start[1] * maze.cell
        self.yaw = math.pi / 2.0 + math.radians(self.rnd.uniform(-2.0, 2.0))
        self.v = self.w = 0.0                   # velocidades reales
        self.cmd = (0.0, 0.0)
        self.t = 0.0

        self.speed_gain, self.turn_gain, self.drift = speed_gain, turn_gain, drift
        self.tau_v, self.tau_w = 0.15, 0.10
        self.length, self.width = 0.20, 0.20    # huella del chasis [m] (medir el real)

        # sensores (en el marco del robot: x adelante, y a la izquierda)
        self.us_pose = ((0.10, 0.0, 0.0), (0.0, 0.10, math.pi / 2), (0.0, -0.10, -math.pi / 2))
        self.us_cone = math.radians(8.0)
        self.us_max_oblique = math.cos(math.radians(30.0))   # más oblicuo que esto: no vuelve
        self.us_noise, self.us_latency = us_noise, us_latency
        self.us_hist = [deque(maxlen=3) for _ in range(3)]
        self.crosstalk = crosstalk
        self.us_jf = [{'last': None, 'pending': None, 'confirms': 0, 'need': 1, 'holds': 0}
                      for _ in range(3)]
        self.fw_us = None                       # última lectura del firmware (sin WiFi)
        self.fw_us_t = -1e9
        self.fw_us_count = 0                    # mediciones terminadas (ultrasonic_cycles)
        self._esp_t = 0.0
        self.us_queue = deque()                 # (t_entrega, lecturas)
        self._next_us = 0.0

        self.imu = imu
        self.imu_zupt = imu_zupt
        self.imu_period = 0.05                  # el firmware publica /imu a 20 Hz
        self.imu_deadband = math.radians(0.3)
        self.imu_gz = 0.0                       # último giro medido (sin sesgo calibrado)
        # error de la calibración inicial y deriva lenta (caminata aleatoria)
        self.imu_bias = math.radians(imu_bias_dps) * self.rnd.choice((-1.0, 1.0))
        self.imu_bias_est = 0.0
        self.imu_bias_walk = math.radians(0.02)  # rad/s por raíz de segundo
        self.imu_noise = math.radians(imu_noise_dps)
        self.imu_latency = imu_latency
        self.imu_yaw = 0.0                      # lo que integra el firmware
        self._t_motion = -10.0
        self.imu_queue = deque()
        self._next_imu = 0.0
        self.collided = False

        # encoders de ranura (20 por vuelta, rueda de 65 mm): cuentan lo que gira cada
        # rueda. enc_gain: diámetro real / nominal; el delantero izquierdo pierde
        # enc_fl_loss de los pulsos (como el del robot).
        self.encoders = encoders
        self.enc_gain, self.enc_fl_loss = enc_gain, enc_fl_loss
        self.enc_rl_mult = enc_rl_mult          # el trasero izquierdo cuenta el doble
        self.wheel_s = [0.0] * 4                # recorrido de cada rueda [m]
        self.enc_ticks = [0] * 4                # pulsos con signo [FL, FR, RL, RR]
        self.enc_wb = 0.15
        self.enc_rnd = random.Random(seed + 1)  # aparte: no cambia el ruido de lo demás

    # ---------- dinámica ----------
    def step(self, dt):
        v_cmd, w_cmd = self.cmd
        v_target = v_cmd * self.speed_gain if abs(v_cmd) > 0.02 else 0.0
        w_target = w_cmd * self.turn_gain if abs(w_cmd) > 0.15 else 0.0
        self.v += (v_target - self.v) * min(1.0, dt / self.tau_v)
        self.w += (w_target - self.w) * min(1.0, dt / self.tau_w)
        w_real = self.w + self.drift * self.v + self.rnd.gauss(0.0, 0.02)
        self.yaw += w_real * dt
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.t += dt
        if self.encoders:
            mtick = math.pi * 0.065 / 20 / self.enc_gain
            for i, side in enumerate((-1, 1, -1, 1)):     # FL, FR, RL, RR (-1 = izq)
                before = self.wheel_s[i]
                self.wheel_s[i] += (self.v + side * w_real * self.enc_wb / 2.0) * dt
                n = int(math.floor(self.wheel_s[i] / mtick)) - int(math.floor(before / mtick))
                if n and i == 0 and self.enc_rnd.random() < self.enc_fl_loss:
                    n = 0
                self.enc_ticks[i] += n * (self.enc_rl_mult if i == 2 else 1)

        self.imu_bias += self.imu_bias_walk * math.sqrt(dt) * self.rnd.gauss(0.0, 1.0)
        gz = w_real + self.imu_bias + self.rnd.gauss(0.0, self.imu_noise)
        if abs(v_cmd) > 1e-3 or abs(w_cmd) > 1e-3:
            self._t_motion = self.t
        r = gz - self.imu_bias_est
        self.imu_gz = r
        if self.imu_zupt and self.t - self._t_motion > 0.3 and abs(r) < 0.035:
            self.imu_bias_est += r * dt / 0.5   # quieto: lo que mide es sesgo
        elif abs(r) >= self.imu_deadband:
            self.imu_yaw += r * dt
        if self._collides():
            self.collided = True

    def _footprint(self):
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        hl, hw = self.length / 2.0, self.width / 2.0
        return [(self.x + c * ax - s * ay, self.y + s * ax + c * ay)
                for ax, ay in ((hl, hw), (hl, -hw), (-hl, -hw), (-hl, hw))]

    def _collides(self):
        pts = self._footprint()
        edges = list(zip(pts, pts[1:] + pts[:1]))
        for seg in self.maze.walls:
            for a, b in edges:
                if _segments_cross(a, b, seg[0], seg[1]):
                    return True
        return False

    # ---------- sensores ----------
    def _range(self, k):
        ox, oy, oa = self.us_pose[k]
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        px, py = self.x + c * ox - s * oy, self.y + s * ox + c * oy
        best = None
        for da in (-self.us_cone, 0.0, self.us_cone):
            for seg in self.maze.walls:
                hit = ray_hit(px, py, self.yaw + oa + da, seg, 3.0)
                if hit and hit[1] >= self.us_max_oblique and (best is None or hit[0] < best):
                    best = hit[0]
        if best is None:
            return 3.0                          # sin eco en 60 ms: el firmware manda 300 cm
        return max(0.02, best + self.rnd.gauss(0.0, self.us_noise))

    def poll(self):
        """
        Lecturas que llegan a la PC en este instante: (ultrasónicos | None, imu | None).

        imu = (yaw envuelto en ±π, giro rad/s), lo que lleva el sensor_msgs/Imu.
        """
        if self.t >= self._next_us:
            self._next_us += 0.1
            raw = [self._range(k) for k in range(3)]
            if self.crosstalk > 0.0:
                for k in range(3):
                    if self.rnd.random() < self.crosstalk:
                        raw[k] = raw[self.rnd.choice([j for j in range(3) if j != k])]
            for k in range(3):
                jf = self.us_jf
                xtalk = any(abs(raw[k] - raw[j]) < US_XTALK and (
                    jf[j]['last'] is None or abs(raw[j] - jf[j]['last']) <= US_JUMP)
                    for j in range(3) if j != k)
                ok = _jump_accept(jf[k], raw[k], xtalk)
                self.us_hist[k].append(raw[k] if ok else jf[k]['last'])
            reading = [sorted(h)[len(h) // 2] for h in self.us_hist]
            self.fw_us, self.fw_us_t = list(reading), self.t
            self.fw_us_count += 1
            self.us_queue.append((self.t + self.us_latency, reading))
        if self.imu and self.t >= self._next_imu:
            self._next_imu += self.imu_period
            yaw = math.atan2(math.sin(self.imu_yaw), math.cos(self.imu_yaw))   # ±180°
            self.imu_queue.append((self.t + self.imu_latency, (yaw, self.imu_gz)))
        us = imu = None
        while self.us_queue and self.us_queue[0][0] <= self.t:
            us = self.us_queue.popleft()[1]
        while self.imu_queue and self.imu_queue[0][0] <= self.t:
            imu = self.imu_queue.popleft()[1]
        return us, imu

    def cell(self):
        c = self.maze.cell
        return (round(self.x / c), round(self.y / c))

    def adjust_yaw(self, delta):
        """Corrección del rumbo del IMU que hace el firmware (deriva vista con las paredes)."""
        self.imu_yaw += delta

    def run_esp(self, esp, period=0.01):
        """Corre el control de la ESP (cada 10 ms, como el firmware) y mueve los motores."""
        if self.t + 1e-9 < self._esp_t:
            return
        self._esp_t = self.t + period
        imu = None
        if self.imu:
            imu = (math.atan2(math.sin(self.imu_yaw), math.cos(self.imu_yaw)), self.imu_gz)
        us = self.fw_us if self.t - self.fw_us_t <= 0.3 else None
        enc = list(self.enc_ticks) if self.encoders else None
        out = esp.step(self.t, period, imu, us, self.adjust_yaw, self.fw_us_count, enc)
        if out and out[0] == 'duty':            # pulso de APPROACH: potencia fija
            out = (out[2] * 0.29 * out[1] / 1023.0, 0.0)
        self.cmd = out
        if abs(self.cmd[0]) > 1e-3 or abs(self.cmd[1]) > 1e-3:
            self._t_motion = self.t             # el IMU no reestima el sesgo andando


US_JUMP, US_CONFIRM, US_XTALK, US_MAX_HOLDS = 0.08, 0.04, 0.03, 3   # = ultrasonic.c


def _jump_accept(f, d, xtalk=False):
    """Filtro de saltos de ultrasonic.c: True si la lectura d se acepta."""
    def reset():
        f.update(last=d, pending=None, confirms=0, holds=0)
    if f['last'] is None or abs(d - f['last']) <= US_JUMP:
        reset()
        return True
    f['holds'] += 1
    if f['holds'] > US_MAX_HOLDS:
        reset()
        return True
    if f['pending'] is not None and abs(d - f['pending']) <= US_CONFIRM:
        f['confirms'] += 1
        if f['confirms'] >= f['need']:
            reset()
            return True
    else:
        f['confirms'] = 0
        f['need'] = 2 if xtalk else 1
    f['pending'] = d
    return False


def _segments_cross(p1, p2, q1, q2):
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    d1, d2 = orient(q1, q2, p1), orient(q1, q2, p2)
    d3, d4 = orient(p1, p2, q1), orient(p1, p2, q2)
    return (d1 * d2 < 0) and (d3 * d4 < 0)
