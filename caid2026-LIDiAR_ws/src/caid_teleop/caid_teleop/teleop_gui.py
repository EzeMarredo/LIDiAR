#!/usr/bin/env python3
"""Panel de control del Armadillo (CAID 2026), estilo telemetría de F1.

Motores (cmd_vel), brazo (arm/command, arm/enable), servo de la ESP32-CAM (HTTP),
video en vivo de la cámara y lectura de ultrasónicos, encoders e IMU, todo en una ventana.

NO usar junto con caid_navigation: los dos publicarían en /cmd_vel.

Uso:
    ros2 run caid_teleop teleop_gui
    # con otra IP de cámara (la muestra el monitor serie de la cámara al arrancar):
    ros2 run caid_teleop teleop_gui --ros-args \
        -p camera.stream_url:=http://172.16.0.60:81/stream -p camera.control_url:=http://172.16.0.60
    # video desde camera_node en lugar de directo de la cámara:
    ros2 run caid_teleop teleop_gui --ros-args -p camera.view:=ros
"""

from collections import deque
import io
import math
import threading
import time
import tkinter as tk
import urllib.parse
import urllib.request

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Imu
from std_msgs.msg import Bool, Float32MultiArray, Int32MultiArray

try:
    from PIL import Image, ImageTk
    HAVE_PIL = True
except ImportError:          # sudo apt install python3-pil python3-pil.imagetk
    HAVE_PIL = False

# ---------------------------------------------------------------- configuración
CAM_HOST = '172.16.0.60'                    # IP de la ESP32-CAM (ver su monitor serie)

# (nombre, mínimo, máximo, home) — mismos límites que arm.c del firmware
ARM_JOINTS = [
    ('BASE', 0, 180, 90),
    ('HOMBRO', 15, 165, 150),
    ('CODO', 15, 165, 30),
    ('PINZA', 0, 180, 90),
]
GRIPPER_OPEN, GRIPPER_CLOSED = 90, 30
CAM_PRESETS = [0, 45, 90, 135, 180]
WHEELS = ['FL', 'FR', 'RL', 'RR']           # orden de /wheel_ticks y /wheel_rpm
V_MAX, W_MAX = 0.40, 8.0                    # escala de los relojes y máximo de los sliders
RPM_MAX = 250.0                             # rojo en la rueda a partir de acá
US_MAX_CM = 100.0                           # largo máximo del cono de radar
US_FREE_CM = 290.0                          # el firmware manda 300 cm cuando no hay nada adelante
ARM_RESEND_S = 0.5                          # reenvío periódico del brazo (best effort)
CAM_W, CAM_H = 400, 300                     # tamaño del video en pantalla
VIDEO_STALE_S = 2.0                         # sin cuadros nuevos por más que esto: SIN SEÑAL
IMU_STALE_S = 0.5                           # sin mensajes de /imu por más que esto: SIN DATOS

# encoders (mismos valores que config.h del firmware)
WHEEL_D = 0.065                             # diámetro de rueda [m]
ENC_PPR = 20                                # pulsos por vuelta
M_PER_TICK = math.pi * WHEEL_D / ENC_PPR    # metros por pulso
ENC_STALE_S = 1.0                           # sin /wheel_ticks por más que esto: SIN DATOS
ENC_SPEED_WIN = 1.0                         # ventana para calcular la velocidad [s]
ENC_UNEVEN_PCT = 10.0                       # diferencia izq/der a partir de la cual se avisa
ENC_STUCK_FRAC = 0.3                        # rueda con menos de esta fracción de las otras: trabada
ENC_PRESENT = (True, True, False, False)    # FL, FR, RL, RR: las traseras no tienen encoder

# ---------------------------------------------------------------- estética
BG = '#0b0d12'
PANEL = '#141821'
PANEL2 = '#1c2230'
GRID = '#151a25'
TROUGH = '#2a3142'
FG = '#e6e9ef'
MUTED = '#6f788a'
RED = '#e10600'
CYAN = '#00d2be'
YELLOW = '#ffd400'
GREEN = '#00e676'
ORANGE = '#ff8700'
SANS = 'DejaVu Sans'
MONO = 'DejaVu Sans Mono'
WHEEL_COLORS = {'FL': CYAN, 'FR': YELLOW, 'RL': GREEN, 'RR': ORANGE}


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def wrap_deg(d):
    """Ángulo en grados a [-180, 180)."""
    return (d + 180.0) % 360.0 - 180.0


def mix(c1, c2, t):
    a = [int(c1[i:i + 2], 16) for i in (1, 3, 5)]
    b = [int(c2[i:i + 2], 16) for i in (1, 3, 5)]
    return '#%02x%02x%02x' % tuple(int(a[k] + (b[k] - a[k]) * t) for k in range(3))


def heat(frac):
    """0 -> gris, después verde -> amarillo -> rojo."""
    if frac <= 0.01:
        return TROUGH
    frac = clamp(frac, 0.0, 1.0)
    if frac < 0.5:
        return mix(GREEN, YELLOW, frac / 0.5)
    return mix(YELLOW, RED, (frac - 0.5) / 0.5)


def distance_color(cm):
    if cm < 10:
        return RED
    if cm < 20:
        return YELLOW
    return GREEN


# ============================================================ video
class CameraFeed:
    """
    Último cuadro JPEG de la ESP32-CAM.

    source = 'http': lee el stream MJPEG directo de la cámara (no necesita camera_node).
    source = 'ros':  toma /camera/image_raw/compressed de camera_node.
    Solo recibe mientras está habilitado (el video ocupa mucho WiFi).
    """

    SOI, EOI = b'\xff\xd8', b'\xff\xd9'

    def __init__(self, node, source, url):
        self.source, self.url = source, url
        self.lock = threading.Lock()
        self.jpg = None
        self.t_jpg = 0.0
        self.frames = 0
        self.enabled = False
        self.error = ''
        self._thread = None
        if source == 'ros':
            node.create_subscription(CompressedImage, '/camera/image_raw/compressed',
                                     self._on_ros, qos_profile_sensor_data)

    def _on_ros(self, msg):
        if self.enabled:
            self._store(bytes(msg.data))

    def _store(self, jpg):
        with self.lock:
            self.jpg = jpg
            self.t_jpg = time.time()
            self.frames += 1

    def latest(self):
        with self.lock:
            return self.jpg, self.t_jpg, self.frames

    def start(self):
        self.enabled = True
        self.error = ''
        if self.source == 'http' and (self._thread is None or not self._thread.is_alive()):
            self._thread = threading.Thread(target=self._http_loop, daemon=True)
            self._thread.start()

    def stop(self):
        self.enabled = False

    def _http_loop(self):
        while self.enabled:
            try:
                with urllib.request.urlopen(self.url, timeout=3.0) as r:
                    self.error = ''
                    buf = b''
                    while self.enabled:
                        chunk = r.read(4096)
                        if not chunk:
                            break
                        buf += chunk
                        while True:                  # puede haber más de un JPEG en el buffer
                            a = buf.find(self.SOI)
                            if a < 0:
                                buf = buf[-1:]       # se guarda el último byte (SOI partido)
                                break
                            b = buf.find(self.EOI, a + 2)
                            if b < 0:
                                buf = buf[a:]
                                break
                            self._store(buf[a:b + 2])
                            buf = buf[b + 2:]
                        if len(buf) > 2_000_000:     # basura sin cerrar un JPEG: se descarta
                            buf = b''
            except Exception as e:  # noqa: B902
                self.error = str(e)
                time.sleep(1.0)                      # reintenta mientras siga habilitado


# ============================================================ nodo ROS
class TeleopNode(Node):

    def __init__(self):
        super().__init__('teleop_gui')
        self.cam_url = str(self.declare_parameter('camera.control_url',
                                                  f'http://{CAM_HOST}').value)
        self.cam_var = str(self.declare_parameter('camera.servo_var', 'servo').value)
        self.cam_view = str(self.declare_parameter('camera.view', 'http').value)       # http | ros
        self.cam_stream = str(self.declare_parameter('camera.stream_url',
                                                     f'http://{CAM_HOST}:81/stream').value)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.arm_pub = self.create_publisher(Float32MultiArray, '/arm/command', 10)
        self.arm_en_pub = self.create_publisher(Bool, '/arm/enable', 10)

        # La ESP32 publica en best effort: un suscriptor reliable no recibiría nada
        qos = qos_profile_sensor_data
        self.create_subscription(Float32MultiArray, '/ultrasonic', self._on_us, qos)
        self.create_subscription(Int32MultiArray, '/wheel_ticks', self._on_ticks, qos)
        self.create_subscription(Float32MultiArray, '/wheel_rpm', self._on_rpm, qos)
        self.create_subscription(Float32MultiArray, '/arm/state', self._on_arm, qos)
        self.create_subscription(Imu, '/imu', self._on_imu, qos)

        self.feed = CameraFeed(self, self.cam_view, self.cam_stream)

        self.lock = threading.Lock()
        self.us = None
        self.us_hist = deque(maxlen=300)          # (t, [front, left, right]) de los últimos ~30 s
        self.imu_hist = deque(maxlen=400)         # (t, yaw [rad], giro z [rad/s], |a| [m/s2])
        self.ticks_hist = deque(maxlen=300)       # (t, [FL, FR, RL, RR]) de los últimos ~30 s
        self.ticks = None
        self.rpm = None
        self.arm_state = None
        self.last_rx = 0.0

        self.motors_enabled = False
        self.v = 0.0
        self.w = 0.0
        self.cam_result = None          # último resultado del servo de la cámara (para el log)
        self.create_timer(0.1, self._publish_cmd)   # 10 Hz: lo necesita el watchdog
        self.get_logger().info(f'Cámara: video {self.cam_stream} | control {self.cam_url}')

    def _on_us(self, msg):
        with self.lock:
            self.us = list(msg.data[:3])
            self.us_hist.append((time.time(), list(msg.data[:3])))
            self.last_rx = time.time()

    def _on_ticks(self, msg):
        now = time.time()
        with self.lock:
            self.ticks = list(msg.data)
            if len(msg.data) >= 4:
                self.ticks_hist.append((now, list(msg.data[:4])))
            self.last_rx = now

    def _on_rpm(self, msg):
        with self.lock:
            self.rpm = list(msg.data)

    def _on_arm(self, msg):
        with self.lock:
            self.arm_state = list(msg.data[:4])

    def _on_imu(self, msg):
        q = msg.orientation
        yaw = 2.0 * math.atan2(q.z, q.w)        # la ESP32 solo estima el rumbo
        a = msg.linear_acceleration
        amag = math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z)
        now = time.time()
        with self.lock:
            self.imu_hist.append((now, yaw, msg.angular_velocity.z, amag))
            self.last_rx = now

    def snapshot(self):
        with self.lock:
            return self.us, self.ticks, self.rpm, self.arm_state, self.last_rx

    def us_history(self):
        with self.lock:
            return list(self.us_hist)

    def imu_history(self):
        with self.lock:
            return list(self.imu_hist)

    def imu_last(self):
        with self.lock:
            return self.imu_hist[-1] if self.imu_hist else None

    def ticks_history(self):
        with self.lock:
            return list(self.ticks_hist)

    def _publish_cmd(self):
        if not self.motors_enabled:
            return                       # sin cmd_vel el watchdog de la ESP32 frena solo
        t = Twist()
        t.linear.x = float(self.v)
        t.angular.z = float(self.w)
        self.cmd_pub.publish(t)

    def set_motion(self, v, w):
        self.v, self.w = v, w

    def stop_motors(self):
        self.v = self.w = 0.0
        self.cmd_pub.publish(Twist())

    def send_arm(self, angles):
        self.arm_pub.publish(Float32MultiArray(data=[float(a) for a in angles]))

    def arm_enable(self, enable):
        self.arm_en_pub.publish(Bool(data=bool(enable)))

    def set_cam_servo(self, deg):
        def worker():
            q = urllib.parse.urlencode({'var': self.cam_var, 'val': int(deg)})
            url = f'{self.cam_url}/control?{q}'
            try:
                with urllib.request.urlopen(url, timeout=2.0) as r:
                    r.read()
                self.cam_result = (True, f'Servo cámara -> {int(deg)}°')
            except Exception as e:  # noqa: B902
                self.cam_result = (False, f'Servo cámara: error ({e})')
            self.get_logger().info(self.cam_result[1])
        threading.Thread(target=worker, daemon=True).start()


# ============================================================ widgets
class Gauge:
    """Reloj tipo velocímetro. signed=True: cero arriba, positivo a la derecha."""

    def __init__(self, parent, label, unit, vmax, signed=False, fmt='{:.2f}', size=140):
        self.vmax, self.signed, self.fmt = vmax, signed, fmt
        self.c = tk.Canvas(parent, width=size, height=size, bg=PANEL, highlightthickness=0)
        s, pad = size, 12
        self.bbox = (pad, pad, s - pad, s - pad)
        self.cx, self.cy = s / 2, s / 2
        self.c.create_arc(*self.bbox, start=225, extent=-270, style='arc',
                          outline=TROUGH, width=10)
        for k in range(11):                               # marcas de escala
            a = math.radians(225 - 27 * k)
            r1, r2 = s / 2 - pad - 9, s / 2 - pad - 15
            self.c.create_line(self.cx + r1 * math.cos(a), self.cy - r1 * math.sin(a),
                               self.cx + r2 * math.cos(a), self.cy - r2 * math.sin(a),
                               fill=MUTED, width=1)
        self.c.create_text(self.cx, self.cy + 20, text=unit, fill=MUTED, font=(SANS, 8))
        self.c.create_text(self.cx, s - 10, text=label, fill=FG, font=(SANS, 9, 'bold italic'))
        self.set(0.0)

    def set(self, value):
        self.c.delete('dyn')
        if self.signed:
            frac = clamp(value / self.vmax, -1.0, 1.0)
            color = CYAN if frac >= 0 else ORANGE
            self.c.create_arc(*self.bbox, start=90, extent=-135 * frac, style='arc',
                              outline=color, width=10, tags='dyn')
        else:
            frac = clamp(abs(value) / self.vmax, 0.0, 1.0)
            self.c.create_arc(*self.bbox, start=225, extent=-270 * frac, style='arc',
                              outline=heat(frac), width=10, tags='dyn')
        self.c.create_text(self.cx, self.cy - 4, text=self.fmt.format(value), fill=FG,
                           font=(MONO, 16, 'bold'), tags='dyn')


class SonarStrip:
    """Diagnóstico de ultrasónicos: valor, estado, frecuencia, ruido e historial de 10 s."""

    H = 38

    def __init__(self, parent):
        self.frame = tk.Frame(parent, bg=PANEL)
        tk.Label(self.frame, text='ULTRASÓNICOS · últimos 10 s (escala 0–100 cm, guías en 10 y 20)',
                 bg=PANEL, fg=MUTED, font=(SANS, 8, 'bold')).grid(
                     row=0, column=0, columnspan=4, sticky='w', pady=(0, 2))
        self.rows = []
        for i, name in enumerate(('FRONT', 'LEFT', 'RIGHT')):
            r = i + 1
            tk.Label(self.frame, text=name, bg=PANEL, fg=FG, width=6, anchor='w',
                     font=(SANS, 9, 'bold italic')).grid(row=r, column=0, sticky='w')
            val = tk.Label(self.frame, text='—', bg=PANEL, fg=MUTED, width=9, anchor='e',
                           font=(MONO, 14, 'bold'))
            val.grid(row=r, column=1)
            info = tk.Label(self.frame, text='', bg=PANEL, fg=MUTED, width=26, anchor='w',
                            justify='left', font=(MONO, 8))
            info.grid(row=r, column=2, padx=6, sticky='w')
            cv = tk.Canvas(self.frame, height=self.H, bg=BG, highlightthickness=0)
            cv.grid(row=r, column=3, sticky='ew', pady=2)
            self.rows.append((val, info, cv))
        self.frame.columnconfigure(3, weight=1)

    def update(self, hist):
        now = time.time()
        for i, (val, info, cv) in enumerate(self.rows):
            pts = [(t, d[i]) for t, d in hist if now - t <= 10.0 and i < len(d)]
            last = pts[-1][1] if pts else None
            recent = [v * 100.0 for t, v in pts if now - t <= 2.0 and 0 <= v * 100.0 < US_FREE_CM]
            rate = sum(1 for t, _ in pts if now - t <= 2.0) / 2.0

            # ---- valor y estado
            if last is None:
                val.config(text='—', fg=MUTED)
                state = 'SIN DATOS'
            elif last < 0:
                val.config(text='SIN RESP', fg=RED)
                state = 'sensor no responde'
            elif last * 100.0 >= US_FREE_CM:
                val.config(text='LIBRE', fg=GREEN)
                state = 'nada adelante'
            else:
                cm = last * 100.0
                val.config(text=f'{cm:5.1f} cm', fg=distance_color(cm))
                state = 'midiendo'
            if recent:
                mean = sum(recent) / len(recent)
                sd = (sum((x - mean) ** 2 for x in recent) / len(recent)) ** 0.5
                stats = f'min {min(recent):4.0f} max {max(recent):4.0f} σ {sd:4.1f}'
            else:
                stats = 'min  --  max  --  σ  --'
            info.config(text=f'{state:<18}{rate:4.1f} Hz\n{stats}')

            # ---- historial
            cv.delete('all')
            w = max(cv.winfo_width(), 50)
            h = self.H
            for ref in (10, 20):
                y = h - h * ref / 100.0
                cv.create_line(0, y, w, y, fill=TROUGH, dash=(2, 3))
            prev = None
            for t, v in pts:
                x = w * (1.0 - (now - t) / 10.0)
                if v < 0:
                    cv.create_line(x, 0, x, h, fill='#4a1515')     # sin respuesta
                    prev = None
                    continue
                cm = min(v * 100.0, 100.0)
                y = h - h * cm / 100.0
                if prev is not None:
                    cv.create_line(prev[0], prev[1], x, y, fill=distance_color(cm), width=2)
                prev = (x, y)


class EncoderStrip:
    """
    Encoders: por rueda ticks, distancia, velocidad y RPM; comparación izquierda/derecha;
    aviso de rueda trabada; e historial de 10 s de la velocidad de cada rueda.
    La velocidad sale de los ticks (más rápida que /wheel_rpm, que el firmware
    calcula una vez por segundo). Los encoders son de un canal: no ven el sentido.
    Las ruedas sin encoder (ENC_PRESENT) se muestran como 'sin encoder'.
    """

    H = 96            # alto del gráfico
    SPAN = 10.0       # segundos de historial

    def __init__(self, parent, on_reset):
        self.frame = tk.Frame(parent, bg=PANEL)
        head = tk.Frame(self.frame, bg=PANEL)
        head.grid(row=0, column=0, columnspan=6, sticky='ew', pady=(0, 4))
        tk.Label(head, text='ENCODERS · desde el último reset (velocidad con los ticks '
                            'del último segundo)',
                 bg=PANEL, fg=MUTED, font=(SANS, 8, 'bold')).pack(side='left')
        flat_button(head, 'RESET TICKS', on_reset).pack(side='right')

        for c, h in enumerate(('RUEDA', 'TICKS', 'DIST', 'VEL', 'RPM')):
            tk.Label(self.frame, text=h, bg=PANEL, fg=MUTED, font=(SANS, 8, 'bold'),
                     anchor='e' if c else 'w', width=7 if c else 6).grid(row=1, column=c,
                                                                         sticky='ew')
        self.rows = []
        for i, name in enumerate(WHEELS):
            r = i + 2
            name_lbl = tk.Label(self.frame, text=f'■ {name}', bg=PANEL, fg=WHEEL_COLORS[name],
                                font=(SANS, 9, 'bold italic'), anchor='w', width=6)
            name_lbl.grid(row=r, column=0, sticky='w')
            cells = []
            for c in range(1, 5):
                lbl = tk.Label(self.frame, text='—', bg=PANEL, fg=FG, font=(MONO, 10),
                               anchor='e', width=7)
                lbl.grid(row=r, column=c, sticky='ew')
                cells.append(lbl)
            self.rows.append((name_lbl, cells))

        self.summary = tk.Label(self.frame, text='', bg=PANEL, fg=MUTED, font=(MONO, 9),
                                anchor='w', justify='left')
        self.summary.grid(row=6, column=0, columnspan=5, sticky='w', pady=(4, 0))

        self.plot = tk.Canvas(self.frame, height=self.H, bg=BG, highlightthickness=0)
        self.plot.grid(row=1, column=5, rowspan=6, sticky='nsew', padx=(10, 0))
        self.frame.columnconfigure(5, weight=1)

    @staticmethod
    def _speed(pts):
        """Velocidad de cada rueda entre pts[0] y pts[-1] [m/s] (None si no hay datos)."""
        (t0, k0), (t1, k1) = pts[0], pts[-1]
        dt = t1 - t0
        if dt <= 0.05:
            return None
        return [(k1[i] - k0[i]) * M_PER_TICK / dt for i in range(4)]

    def update(self, hist, rpm, offset):
        now = time.time()
        fresh = bool(hist) and now - hist[-1][0] <= ENC_STALE_S
        rate = sum(1 for p in hist if now - p[0] <= 2.0) / 2.0
        present = [i for i in range(4) if ENC_PRESENT[i]]

        # ---- velocidad actual: ticks del último segundo
        win = [p for p in hist if now - p[0] <= ENC_SPEED_WIN + 0.1]
        speeds = self._speed(win) if fresh and len(win) >= 2 else None

        # rueda trabada: mucho más lenta que las otras ruedas CON encoder, con el robot andando
        stuck = [False] * 4
        if speeds:
            for i in present:
                others = [speeds[j] for j in present if j != i]
                if others:
                    mean = sum(others) / len(others)
                    stuck[i] = mean > 0.05 and speeds[i] < ENC_STUCK_FRAC * mean

        last = hist[-1][1] if hist else None
        for i, (name_lbl, cells) in enumerate(self.rows):
            name = WHEELS[i]
            if not ENC_PRESENT[i]:
                name_lbl.config(fg=MUTED, text=f'□ {name}')
                cells[0].config(text='sin', fg=MUTED)
                cells[1].config(text='encoder', fg=MUTED)
                cells[2].config(text='', fg=MUTED)
                cells[3].config(text='', fg=MUTED)
                continue
            name_lbl.config(fg=RED if stuck[i] else WHEEL_COLORS[name],
                            text=f'■ {name}' + ('!' if stuck[i] else ''))
            if last is None or not fresh:
                for c in cells:
                    c.config(text='—', fg=MUTED)
                continue
            ticks = last[i] - offset[i]
            cells[0].config(text=f'{ticks:d}', fg=FG)
            cells[1].config(text=f'{ticks * M_PER_TICK:5.2f} m', fg=FG)
            v = speeds[i] if speeds else 0.0
            cells[2].config(text=f'{v:4.2f}', fg=RED if stuck[i] else FG)
            r = rpm[i] if rpm and i < len(rpm) else 0.0
            cells[3].config(text=f'{r:5.0f}', fg=FG)

        # ---- resumen izquierda / derecha (solo con las ruedas que tienen encoder)
        left_idx = [i for i in (0, 2) if ENC_PRESENT[i]]
        right_idx = [i for i in (1, 3) if ENC_PRESENT[i]]
        if not fresh:
            self.summary.config(text=f'SIN DATOS ({rate:.1f} Hz): ¿llegan /wheel_ticks?', fg=RED)
        elif speeds and left_idx and right_idx:
            left = sum(speeds[i] for i in left_idx) / len(left_idx)
            right = sum(speeds[i] for i in right_idx) / len(right_idx)
            top = max(left, right)
            txt = f'IZQ {left:4.2f} m/s · DER {right:4.2f} m/s'
            color = FG
            if top > 0.03:
                diff = (left - right) / top * 100.0
                txt += f' · diferencia {diff:+5.1f} %'
                if abs(diff) > ENC_UNEVEN_PCT:
                    side = 'izquierdo' if diff < 0 else 'derecho'
                    txt += f'  <- el lado {side} tira menos'
                    color = YELLOW
            if any(stuck):
                names = ', '.join(WHEELS[i] for i in present if stuck[i])
                txt += f'\nRUEDA TRABADA O SIN SEÑAL: {names}'
                color = RED
            self.summary.config(text=txt + f'   ({rate:.1f} Hz)', fg=color)
        else:
            self.summary.config(text=f'quieto ({rate:.1f} Hz)', fg=MUTED)

        self._draw_plot(hist, now)

    def _draw_plot(self, hist, now):
        c = self.plot
        c.delete('all')
        w = max(c.winfo_width(), 80)
        h = max(c.winfo_height(), self.H)
        vmax = max(V_MAX, 0.1)

        def y_of(v):
            return h - 4 - clamp(v / vmax, 0.0, 1.0) * (h - 12)

        for frac in (0.5, 1.0):
            c.create_line(0, y_of(vmax * frac), w, y_of(vmax * frac), fill=TROUGH, dash=(2, 3))
        c.create_text(4, y_of(vmax) + 7, text=f'{vmax:.2f} m/s', anchor='w', fill=MUTED,
                      font=(MONO, 7))

        # velocidad de cada rueda con encoder a lo largo del tiempo (ventana móvil de 0.5 s)
        pts = [p for p in hist if now - p[0] <= self.SPAN + 0.6]
        series = [[] for _ in range(4)]
        k = 0
        for j in range(len(pts)):
            t, kj = pts[j]
            while k < j and t - pts[k][0] > 0.5:
                k += 1
            if k < j and now - t <= self.SPAN:
                t0, k0 = pts[k]
                dt = t - t0
                if dt > 0.05:
                    x = w * (1.0 - (now - t) / self.SPAN)
                    for i in range(4):
                        if ENC_PRESENT[i]:
                            series[i].append((x, y_of((kj[i] - k0[i]) * M_PER_TICK / dt)))
        for i, name in enumerate(WHEELS):
            if ENC_PRESENT[i] and len(series[i]) >= 2:
                flat = [v for p in series[i] for v in p]
                c.create_line(*flat, fill=WHEEL_COLORS[name], width=2)


class ImuStrip:
    """IMU: brújula con el rumbo, valores actuales e historial de 10 s (yaw y giro)."""

    CS = 104          # tamaño de la brújula
    H = 104           # alto del gráfico
    SPAN = 10.0       # segundos de historial

    def __init__(self, parent, on_zero):
        self.frame = tk.Frame(parent, bg=PANEL)
        head = tk.Frame(self.frame, bg=PANEL)
        head.grid(row=0, column=0, columnspan=3, sticky='ew', pady=(0, 4))
        tk.Label(head, text='IMU · rumbo (yaw, + = giro a la izquierda) y velocidad de giro, '
                            'últimos 10 s',
                 bg=PANEL, fg=MUTED, font=(SANS, 8, 'bold')).pack(side='left')
        flat_button(head, 'YAW = 0', on_zero).pack(side='right')

        self.compass = tk.Canvas(self.frame, width=self.CS, height=self.CS, bg=BG,
                                 highlightthickness=0)
        self.compass.grid(row=1, column=0, padx=(0, 8))
        self.info = tk.Label(self.frame, text='', bg=PANEL, fg=FG, font=(MONO, 10),
                             justify='left', anchor='nw', width=18)
        self.info.grid(row=1, column=1, sticky='nw')
        self.plot = tk.Canvas(self.frame, height=self.H, bg=BG, highlightthickness=0)
        self.plot.grid(row=1, column=2, sticky='ew')
        self.frame.columnconfigure(2, weight=1)

    def update(self, hist, offset):
        now = time.time()
        pts = [(t, wrap_deg(math.degrees(yaw - offset)), math.degrees(gz), amag)
               for t, yaw, gz, amag in hist if now - t <= self.SPAN]
        fresh = bool(pts) and now - pts[-1][0] <= IMU_STALE_S
        rate = sum(1 for p in pts if now - p[0] <= 2.0) / 2.0

        if fresh:
            _, yaw, gz, amag = pts[-1]
            self._draw_compass(yaw)
            self.info.config(fg=FG, text=(f'YAW  {yaw:+7.1f}°\n'
                                          f'GIRO {gz:+7.1f}°/s\n'
                                          f'|a|  {amag:7.2f} m/s²\n'
                                          f'{rate:5.1f} Hz'))
        else:
            self._draw_compass(None)
            self.info.config(fg=RED, text=f'SIN DATOS\n\n¿IMU conectada?\n{rate:5.1f} Hz')
        self._draw_plot(pts, now)

    def _draw_compass(self, yaw):
        c = self.compass
        c.delete('all')
        s = self.CS
        cx = cy = s / 2
        r = s / 2 - 8
        c.create_oval(cx - r, cy - r, cx + r, cy + r, outline=TROUGH, width=2)
        for k in range(12):                                  # marcas cada 30°
            a = math.radians(k * 30)
            r1 = r - (9 if k % 3 == 0 else 4)
            c.create_line(cx + r * math.sin(a), cy - r * math.cos(a),
                          cx + r1 * math.sin(a), cy - r1 * math.cos(a), fill=MUTED)
        c.create_text(cx, cy - r + 16, text='0', fill=MUTED, font=(MONO, 7))
        c.create_text(cx - r + 16, cy, text='+90', fill=MUTED, font=(MONO, 7))
        c.create_text(cx + r - 16, cy, text='-90', fill=MUTED, font=(MONO, 7))
        if yaw is None:
            c.create_text(cx, cy, text='—', fill=MUTED, font=(MONO, 14, 'bold'))
            return
        a = math.radians(yaw)                                # positivo: aguja hacia la izquierda
        tx, ty = cx - (r - 6) * math.sin(a), cy - (r - 6) * math.cos(a)
        c.create_line(cx, cy, tx, ty, fill=CYAN, width=4, arrow='last', arrowshape=(10, 12, 4))
        c.create_oval(cx - 4, cy - 4, cx + 4, cy + 4, fill=FG, outline='')

    def _draw_plot(self, pts, now):
        c = self.plot
        c.delete('all')
        w = max(c.winfo_width(), 80)
        h = self.H

        def y_of(v):                                         # escala ±180 (° y °/s)
            return h / 2 - (clamp(v, -180.0, 180.0) / 180.0) * (h / 2 - 4)

        for ref in (-90, 0, 90):
            if ref == 0:
                c.create_line(0, y_of(ref), w, y_of(ref), fill=TROUGH)
            else:
                c.create_line(0, y_of(ref), w, y_of(ref), fill=TROUGH, dash=(2, 3))
        c.create_text(4, y_of(90) - 7, text='+90', anchor='w', fill=MUTED, font=(MONO, 7))
        c.create_text(4, y_of(-90) + 7, text='-90', anchor='w', fill=MUTED, font=(MONO, 7))
        c.create_text(w - 4, 8, text='yaw [°]', anchor='e', fill=CYAN, font=(MONO, 8, 'bold'))
        c.create_text(w - 4, 20, text='giro [°/s]', anchor='e', fill=ORANGE, font=(MONO, 8, 'bold'))

        prev_y = prev_g = None
        for t, yaw, gz, _ in pts:
            x = w * (1.0 - (now - t) / self.SPAN)
            yy, yg = y_of(yaw), y_of(gz)
            if prev_g is not None:
                c.create_line(prev_g[0], prev_g[1], x, yg, fill=ORANGE, width=1)
            # no unir el salto de +180 a -180
            if prev_y is not None and abs(yaw - prev_y[2]) < 180.0:
                c.create_line(prev_y[0], prev_y[1], x, yy, fill=CYAN, width=2)
            prev_y, prev_g = (x, yy, yaw), (x, yg)


class Toggle(tk.Button):
    """Interruptor ON/OFF con color."""

    def __init__(self, parent, name, color_on, command, font_size=11):
        super().__init__(parent, relief='flat', bd=0, font=(SANS, font_size, 'bold italic'),
                         padx=10, pady=6, cursor='hand2', command=self._click)
        self.name, self.color_on, self.cb = name, color_on, command
        self.on = False
        self._paint()

    def _click(self):
        self.set(not self.on)
        self.cb(self.on)

    def set(self, on):
        self.on = bool(on)
        self._paint()

    def _paint(self):
        if self.on:
            self.config(text=f'● {self.name}  ON', bg=self.color_on, fg=BG,
                        activebackground=self.color_on, activeforeground=BG)
        else:
            self.config(text=f'○ {self.name}  OFF', bg=PANEL2, fg=MUTED,
                        activebackground=TROUGH, activeforeground=FG)


def styled_scale(parent, frm, to, res, accent, **kw):
    """Slider con la perilla del color del panel (bg = color de la perilla en tk.Scale)."""
    return tk.Scale(parent, from_=frm, to=to, resolution=res, orient='horizontal',
                    length=200, showvalue=0, bg=accent, troughcolor=TROUGH,
                    activebackground=mix(accent, '#ffffff', 0.45),
                    highlightthickness=0, bd=0, sliderrelief='flat', sliderlength=26,
                    width=16, cursor='hand2', **kw)


def flat_button(parent, text, command=None, color=PANEL2, fg=FG, **kw):
    return tk.Button(parent, text=text, command=command, relief='flat', bd=0, bg=color,
                     fg=fg, activebackground=CYAN, activeforeground=BG, cursor='hand2',
                     font=(SANS, 9, 'bold'), padx=8, pady=5, **kw)


def panel(parent, title, accent):
    f = tk.Frame(parent, bg=PANEL, padx=12, pady=10)
    head = tk.Frame(f, bg=PANEL)
    head.pack(fill='x', pady=(0, 8))
    tk.Frame(head, bg=accent, width=4, height=18).pack(side='left', padx=(0, 8))
    tk.Label(head, text=title, bg=PANEL, fg=FG, font=(SANS, 13, 'bold italic')).pack(side='left')
    return f


class AngleControl:
    """
    Control de un ángulo: botones -10 -1 +1 +10 (mantener apretado repite),
    casilla para escribir el valor (Enter), slider y rueda del mouse.
    """

    def __init__(self, parent, name, lo, hi, init, accent, on_change=None,
                 bg=PANEL, show_real=True, presets=None):
        self.lo, self.hi, self.accent = lo, hi, accent
        self.on_change = None               # se asigna al final: no dispara al construir
        self.value = int(init)
        self._repeat = None

        self.frame = tk.Frame(parent, bg=bg, pady=5)
        top = tk.Frame(self.frame, bg=bg)
        top.pack(fill='x')
        tk.Label(top, text=name, bg=bg, fg=FG, font=(SANS, 10, 'bold italic')).pack(side='left')
        self.real = None
        if show_real:
            self.real = tk.Label(top, text='real ---°', bg=bg, fg=MUTED, font=(MONO, 9))
            self.real.pack(side='right')

        row = tk.Frame(self.frame, bg=bg)
        row.pack(fill='x', pady=(4, 2))
        for txt, d in (('−10', -10), ('−1', -1)):
            self._step_button(row, txt, d).pack(side='left', padx=1)
        self.var = tk.StringVar(value=str(self.value))
        self.entry = tk.Entry(row, textvariable=self.var, width=4, justify='center',
                              font=(MONO, 15, 'bold'), bg=PANEL2, fg=accent,
                              insertbackground=accent, relief='flat', highlightthickness=1,
                              highlightcolor=accent, highlightbackground=TROUGH)
        self.entry.pack(side='left', expand=True, fill='x', padx=(6, 0))
        tk.Label(row, text='°', bg=bg, fg=accent, font=(MONO, 15, 'bold')).pack(side='left', padx=(0, 6))
        for txt, d in (('+1', 1), ('+10', 10)):
            self._step_button(row, txt, d).pack(side='left', padx=1)

        self.entry.bind('<Return>', self._commit_entry)
        self.entry.bind('<KP_Enter>', self._commit_entry)
        self.entry.bind('<FocusOut>', self._commit_entry)
        self.entry.bind('<Escape>', lambda e: self._leave_entry())

        self.scale = styled_scale(self.frame, lo, hi, 1, accent, command=self._from_scale)
        self.scale.pack(fill='x', pady=(2, 0))
        self.scale.set(self.value)

        for w in (self.scale, self.entry):
            w.bind('<Button-4>', lambda e: self.step(1))           # rueda arriba (Linux)
            w.bind('<Button-5>', lambda e: self.step(-1))          # rueda abajo (Linux)
            w.bind('<MouseWheel>', lambda e: self.step(1 if e.delta > 0 else -1))

        if presets:
            pr = tk.Frame(self.frame, bg=bg)
            pr.pack(fill='x', pady=(4, 0))
            for p in presets:
                tk.Button(pr, text=str(p), command=lambda v=p: self.set(v), relief='flat', bd=0,
                          bg=PANEL2 if bg == PANEL else PANEL, fg=FG, activebackground=accent,
                          activeforeground=BG, font=(MONO, 9, 'bold'), cursor='hand2',
                          pady=3).pack(side='left', expand=True, fill='x', padx=1)

        self.on_change = on_change

    # ---- botones con repetición al mantener apretado
    def _step_button(self, parent, txt, d):
        b = tk.Label(parent, text=txt, bg=PANEL2, fg=FG, font=(SANS, 10, 'bold'),
                     width=4, pady=5, cursor='hand2')
        b.bind('<ButtonPress-1>', lambda e: self._press(b, d))
        b.bind('<ButtonRelease-1>', lambda e: self._release(b))
        return b

    def _press(self, b, d):
        b.config(bg=self.accent, fg=BG)
        self.step(d)
        self._repeat = b.after(400, lambda: self._auto(b, d))   # espera y empieza a repetir

    def _auto(self, b, d):
        self.step(d)
        self._repeat = b.after(70, lambda: self._auto(b, d))

    def _release(self, b):
        b.config(bg=PANEL2, fg=FG)
        if self._repeat:
            b.after_cancel(self._repeat)
            self._repeat = None

    # ---- valor
    def _from_scale(self, v):
        v = int(round(float(v)))
        self.value = v
        self.var.set(str(v))
        if self.on_change:
            self.on_change(v)

    def set(self, v):
        v = int(clamp(round(v), self.lo, self.hi))
        if v == self.value:
            self.var.set(str(v))
            return
        self.scale.set(v)                   # dispara _from_scale

    def get(self):
        return self.value

    def step(self, d):
        self.set(self.value + d)

    def set_real(self, a):
        if self.real is not None:
            self.real.config(text=f'real {a:03.0f}°')

    def _commit_entry(self, event=None):
        txt = self.var.get().strip().replace(',', '.')
        try:
            v = float(txt)
        except ValueError:
            self.var.set(str(self.value))   # texto inválido: vuelve al valor actual
            return
        self.set(v)
        if event is not None and event.type != tk.EventType.FocusOut:
            self._leave_entry()

    def _leave_entry(self):
        self.var.set(str(self.value))
        self.frame.winfo_toplevel().focus_set()


# ============================================================ ventana
class App:

    def __init__(self, root, node):
        self.root, self.node = root, node
        self.t0 = time.time()
        self._arm_send_pending = None
        self._cam_send_pending = None
        self._key_stop_pending = None
        self._arm_synced = False
        self._last_arm_resend = 0.0
        self.tick_offset = [0, 0, 0, 0]
        self.yaw_offset = 0.0
        self._last_cam_result = None
        self._photo = None                  # referencia al cuadro (si no, Tk lo borra)
        self._drawn_frames = -1
        self._fps_frames, self._fps_t, self._fps = 0, time.time(), 0.0

        root.title('ARMADILLO // TELEMETRY')
        root.configure(bg=BG)
        root.geometry('1660x1080')
        root.minsize(1400, 860)
        root.protocol('WM_DELETE_WINDOW', self.on_close)

        # orden de empaquetado: cabecera arriba, pie abajo, el cuerpo ocupa el resto
        self._build_header()
        self._build_footer()
        body = tk.Frame(root, bg=BG)
        body.pack(fill='both', expand=True, padx=10, pady=(0, 6))
        body.rowconfigure(0, weight=1)
        body.columnconfigure(0, weight=1, minsize=300)
        body.columnconfigure(1, weight=3)
        body.columnconfigure(2, weight=1, minsize=380)
        self._build_drive(body).grid(row=0, column=0, sticky='nsew', padx=(0, 8))
        self._build_car(body).grid(row=0, column=1, sticky='nsew')
        self._build_arm(body).grid(row=0, column=2, sticky='nsew', padx=(8, 0))

        self._bind_keys()
        self.log('Panel listo. Habilitá DRIVE o ARM para empezar.')
        self.refresh()

    # ---------------------------------------------------- cabecera
    def _build_header(self):
        h = tk.Frame(self.root, bg=BG, pady=8)
        h.pack(side='top', fill='x', padx=10)
        tk.Frame(h, bg=RED, width=8, height=34).pack(side='left', padx=(0, 10))
        tk.Label(h, text='ARMADILLO', bg=BG, fg=FG,
                 font=(SANS, 22, 'bold italic')).pack(side='left')
        tk.Label(h, text='  LIDiAR · CAID 2026 · TELEMETRY', bg=BG, fg=MUTED,
                 font=(SANS, 10, 'italic')).pack(side='left', pady=(8, 0))

        tk.Button(h, text='■  E-STOP', command=self.emergency, relief='flat', bd=0,
                  bg=RED, fg='white', activebackground='#8e0000', activeforeground='white',
                  font=(SANS, 13, 'bold italic'), padx=18, pady=6,
                  cursor='hand2').pack(side='right')

        self.lights = {}
        for name in ('VIDEO', 'IMU', 'ENC', 'ARM', 'DRIVE', 'ESP32'):
            box = tk.Frame(h, bg=BG, padx=10)
            box.pack(side='right')
            c = tk.Canvas(box, width=14, height=14, bg=BG, highlightthickness=0)
            c.pack(side='left', padx=(0, 5))
            dot = c.create_oval(2, 2, 12, 12, fill=TROUGH, outline='')
            tk.Label(box, text=name, bg=BG, fg=MUTED, font=(SANS, 9, 'bold')).pack(side='left')
            self.lights[name] = (c, dot)

        self.timer_label = tk.Label(h, text='SESSION 00:00', bg=BG, fg=YELLOW,
                                    font=(MONO, 13, 'bold'))
        self.timer_label.pack(side='right', padx=20)

    def _light(self, name, color):
        c, dot = self.lights[name]
        c.itemconfig(dot, fill=color)

    # ---------------------------------------------------- DRIVE
    def _labeled_scale(self, parent, title, frm, to, res, init, accent, fmt):
        tk.Label(parent, text=title, bg=PANEL, fg=MUTED,
                 font=(SANS, 8, 'bold')).pack(anchor='w', pady=(6, 0))
        row = tk.Frame(parent, bg=PANEL)
        row.pack(fill='x')
        val = tk.Label(row, text=fmt.format(init), bg=PANEL, fg=accent,
                       font=(MONO, 12, 'bold'), width=6)
        val.pack(side='right')
        s = styled_scale(row, frm, to, res, accent,
                         command=lambda v: val.config(text=fmt.format(float(v))))
        s.pack(side='left', fill='x', expand=True, pady=4)
        s.set(init)
        return s

    def _build_drive(self, parent):
        f = panel(parent, 'DRIVE', CYAN)

        self.drive_toggle = Toggle(f, 'MOTORES', CYAN, self.set_motors)
        self.drive_toggle.pack(fill='x', pady=(0, 6))

        self.v_scale = self._labeled_scale(f, 'ACELERADOR  m/s', 0.05, V_MAX, 0.01, 0.30,
                                           CYAN, '{:.2f}')
        self.w_scale = self._labeled_scale(f, 'GIRO  rad/s', 0.5, W_MAX, 0.1, 4.0,
                                           CYAN, '{:.1f}')

        pad = tk.Frame(f, bg=PANEL, pady=12)
        pad.pack()
        self.dpad = {}
        specs = {'up': ('▲', 0, 1, 1, 0), 'left': ('◀', 1, 0, 0, 1), 'right': ('▶', 1, 2, 0, -1),
                 'down': ('▼', 2, 1, -1, 0)}
        for key, (sym, r, col, dv, dw) in specs.items():
            b = tk.Label(pad, text=sym, bg=PANEL2, fg=FG, width=4, height=2,
                         font=(SANS, 16, 'bold'), cursor='hand2')
            b.grid(row=r, column=col, padx=3, pady=3)
            b.bind('<ButtonPress-1>', lambda e, k=key, a=dv, z=dw: self.motion_start(a, z, k))
            b.bind('<ButtonRelease-1>', lambda e: self.motion_stop())
            self.dpad[key] = b
        stop = tk.Label(pad, text='■', bg=RED, fg='white', width=4, height=2,
                        font=(SANS, 16, 'bold'), cursor='hand2')
        stop.grid(row=1, column=1, padx=3, pady=3)
        stop.bind('<ButtonPress-1>', lambda e: self.motion_stop())

        gauges = tk.Frame(f, bg=PANEL)
        gauges.pack()
        self.g_v = Gauge(gauges, 'VELOCIDAD', 'm/s', V_MAX, signed=True, fmt='{:+.2f}')
        self.g_v.c.grid(row=0, column=0, padx=4)
        self.g_w = Gauge(gauges, 'GIRO', 'rad/s', W_MAX, signed=True, fmt='{:+.1f}')
        self.g_w.c.grid(row=0, column=1, padx=4)

        tk.Label(f, text='Mantené apretado para moverte\nTeclado: flechas / WASD · ESPACIO = stop',
                 bg=PANEL, fg=MUTED, font=(SANS, 8), justify='center').pack(pady=(6, 0))
        return f

    def set_motors(self, on):
        if not on:
            self.node.stop_motors()
            self.motion_stop()
        self.node.motors_enabled = on
        self.log('Motores ' + ('HABILITADOS' if on else 'deshabilitados'))

    def motion_start(self, dv, dw, key=None):
        if not self.drive_toggle.on:
            self.log('Habilitá MOTORES para moverte')
            return
        for k, b in self.dpad.items():
            b.config(bg=CYAN if k == key else PANEL2, fg=BG if k == key else FG)
        self.node.set_motion(dv * self.v_scale.get(), dw * self.w_scale.get())

    def motion_stop(self):
        for b in self.dpad.values():
            b.config(bg=PANEL2, fg=FG)
        self.node.set_motion(0.0, 0.0)

    def _typing(self):
        """True si el foco está en una casilla de texto (no mover el robot al tipear)."""
        return isinstance(self.root.focus_get(), tk.Entry)

    def _bind_keys(self):
        moves = {'Up': (1, 0, 'up'), 'w': (1, 0, 'up'), 'Down': (-1, 0, 'down'),
                 's': (-1, 0, 'down'), 'Left': (0, 1, 'left'), 'a': (0, 1, 'left'),
                 'Right': (0, -1, 'right'), 'd': (0, -1, 'right')}
        for key, (dv, dw, k) in moves.items():
            self.root.bind(f'<KeyPress-{key}>', lambda e, a=dv, z=dw, kk=k: self.key_move(a, z, kk))
            self.root.bind(f'<KeyRelease-{key}>', lambda e: self.key_release())
        self.root.bind('<space>', lambda e: None if self._typing() else self.motion_stop())

    # el autorepeat del teclado manda press/release seguidos: se frena con un pequeño retardo
    def key_move(self, dv, dw, key):
        if self._typing():
            return
        if self._key_stop_pending:
            self.root.after_cancel(self._key_stop_pending)
            self._key_stop_pending = None
        self.motion_start(dv, dw, key)

    def key_release(self):
        if self._typing():
            return
        self._key_stop_pending = self.root.after(80, self.motion_stop)

    # ---------------------------------------------------- vista del auto + video + sensores
    def _build_car(self, parent):
        f = panel(parent, 'CAR VIEW', YELLOW)

        # de abajo hacia arriba: encoders, IMU, ultrasónicos
        self.enc_strip = EncoderStrip(f, self.zero_ticks)
        self.enc_strip.frame.pack(side='bottom', fill='x', pady=(8, 0))

        self.imu_strip = ImuStrip(f, self.zero_yaw)
        self.imu_strip.frame.pack(side='bottom', fill='x', pady=(8, 0))

        self.sonar = SonarStrip(f)
        self.sonar.frame.pack(side='bottom', fill='x', pady=(8, 0))

        top = tk.Frame(f, bg=PANEL)
        top.pack(fill='both', expand=True)

        # ---- video (derecha)
        cam = tk.Frame(top, bg=PANEL)
        cam.pack(side='right', fill='y', padx=(8, 0))
        head = tk.Frame(cam, bg=PANEL)
        head.pack(fill='x', pady=(0, 4))
        tk.Label(head, text='CÁMARA EN VIVO', bg=PANEL, fg=FG,
                 font=(SANS, 10, 'bold italic')).pack(side='left')
        self.video_toggle = Toggle(head, 'VIDEO', YELLOW, self.set_video, font_size=9)
        self.video_toggle.pack(side='right')
        box = tk.Frame(cam, bg=BG, width=CAM_W, height=CAM_H)
        box.pack()
        box.pack_propagate(False)
        self.cam_label = tk.Label(box, bg=BG, fg=MUTED, font=(SANS, 11, 'bold'),
                                  text='VIDEO OFF', justify='center')
        self.cam_label.pack(fill='both', expand=True)
        src = (f'stream {self.node.cam_stream}' if self.node.cam_view == 'http'
               else 'topic /camera/image_raw/compressed')
        self.cam_info = tk.Label(cam, text=f'fuente: {src}', bg=PANEL, fg=MUTED,
                                 font=(MONO, 8), anchor='w', justify='left', wraplength=CAM_W)
        self.cam_info.pack(fill='x', pady=(4, 0))
        if not HAVE_PIL:
            self.cam_label.config(text='Falta Pillow:\nsudo apt install python3-pil python3-pil.imagetk',
                                  fg=RED)

        # ---- vista del auto (izquierda, ocupa el resto)
        self.car = tk.Canvas(top, bg=BG, highlightthickness=0, width=360, height=300)
        self.car.pack(side='left', fill='both', expand=True)
        return f

    def set_video(self, on):
        if on and not HAVE_PIL:
            self.video_toggle.set(False)
            self.log('Para ver video: sudo apt install python3-pil python3-pil.imagetk')
            return
        if on:
            self.node.feed.start()
            self.log('Video ON (ocupa ancho de banda del WiFi)')
        else:
            self.node.feed.stop()
            self._photo = None
            self.cam_label.config(image='', text='VIDEO OFF', fg=MUTED)
            self.log('Video OFF')

    def update_video(self):
        on = self.video_toggle.on
        jpg, t_jpg, frames = self.node.feed.latest()
        now = time.time()

        # cuadros por segundo
        if now - self._fps_t >= 1.0:
            self._fps = (frames - self._fps_frames) / (now - self._fps_t)
            self._fps_frames, self._fps_t = frames, now

        live = on and jpg is not None and now - t_jpg <= VIDEO_STALE_S
        self._light('VIDEO', YELLOW if live else (RED if on else TROUGH))
        if not on:
            return
        if not live:
            err = self.node.feed.error
            self._photo = None
            self.cam_label.config(image='', fg=RED,
                                  text='SIN SEÑAL' + (f'\n\n{err[:80]}' if err else ''))
            return
        if frames == self._drawn_frames:
            return                                   # no hay cuadro nuevo
        try:
            img = Image.open(io.BytesIO(jpg))
            img.load()
        except Exception:  # noqa: B902
            return                                   # JPEG cortado: se espera el próximo
        scale = min(CAM_W / img.width, CAM_H / img.height)
        img = img.resize((max(1, int(img.width * scale)), max(1, int(img.height * scale))))
        self._photo = ImageTk.PhotoImage(img)
        self.cam_label.config(image=self._photo, text='')
        self._drawn_frames = frames
        src = 'HTTP' if self.node.cam_view == 'http' else 'ROS'
        self.cam_info.config(text=f'{src} · {img.width}x{img.height} en pantalla · '
                                  f'{self._fps:4.1f} fps')

    def draw_car(self, us, ticks, rpm):
        c = self.car
        W = max(c.winfo_width(), 200)
        H = max(c.winfo_height(), 200)
        s = min(W / 440.0, H / 520.0)              # escala según el tamaño de la ventana

        def font(size, style='bold'):
            return (MONO if style == 'mono' else SANS, max(7, int(size * s)),
                    'bold' if style == 'mono' else style)

        c.delete('all')
        cx, cy = W / 2, H / 2 + 20 * s
        step = max(12, int(22 * s))
        for x in range(0, int(W), step):
            c.create_line(x, 0, x, H, fill=GRID)
        for y in range(0, int(H), step):
            c.create_line(0, y, W, y, fill=GRID)

        hw, hl = 58 * s, 92 * s          # medio ancho / medio largo del chasis

        # ---- radar de ultrasónicos: frente, izquierda, derecha
        names = ['FRONT', 'LEFT', 'RIGHT']
        origins = [(cx, cy - hl, 90), (cx - hw, cy, 180), (cx + hw, cy, 0)]
        for i, (ox, oy, ang) in enumerate(origins):
            val = us[i] if us and i < len(us) else None
            if val is None or val < 0:
                r, color, txt = 70 * s, MUTED, '—'
            else:
                cm = val * 100.0
                r = (28 + 140 * clamp(cm, 0, US_MAX_CM) / US_MAX_CM) * s
                if cm >= US_FREE_CM:
                    color, txt = GREEN, 'LIBRE'
                else:
                    color, txt = distance_color(cm), f'{cm:.0f} cm'
            c.create_arc(ox - r, oy - r, ox + r, oy + r, start=ang - 16, extent=32,
                         style='pieslice', fill=color, outline=color, stipple='gray25')
            c.create_arc(ox - r, oy - r, ox + r, oy + r, start=ang - 16, extent=32,
                         style='arc', outline=color, width=2)
            tx = ox + (r + 30 * s) * math.cos(math.radians(ang))
            ty = oy - (r + 20 * s) * math.sin(math.radians(ang))
            c.create_text(tx, ty, text=txt, fill=color, font=font(13, 'mono'))
            c.create_text(tx, ty + 16 * s, text=names[i], fill=MUTED, font=font(8))

        # ---- chasis
        c.create_rectangle(cx - hw, cy - hl, cx + hw, cy + hl, fill=PANEL2, outline=RED, width=2)
        c.create_polygon(cx - 22 * s, cy - hl, cx + 22 * s, cy - hl, cx, cy - hl - 18 * s,
                         fill=RED, outline=RED)
        c.create_text(cx, cy + hl - 16 * s, text='ARMADILLO', fill=MUTED,
                      font=font(9, 'bold italic'))

        # ---- ruedas: color por RPM
        wpos = {'FL': (cx - hw - 16 * s, cy - 52 * s), 'FR': (cx + hw + 16 * s, cy - 52 * s),
                'RL': (cx - hw - 16 * s, cy + 52 * s), 'RR': (cx + hw + 16 * s, cy + 52 * s)}
        for i, name in enumerate(WHEELS):
            wx, wy = wpos[name]
            r = rpm[i] if rpm and i < len(rpm) else 0.0
            t = ((ticks[i] - self.tick_offset[i])
                 if ticks and i < len(ticks) and ENC_PRESENT[i] else None)
            c.create_rectangle(wx - 13 * s, wy - 28 * s, wx + 13 * s, wy + 28 * s,
                               fill=heat(r / RPM_MAX), outline='#000', width=2)
            side = -1 if name.endswith('L') else 1
            tx = wx + side * 46 * s
            c.create_text(tx, wy - 17 * s, text=name, fill=FG, font=font(10, 'bold italic'))
            c.create_text(tx, wy + 2 * s, text=f'{r:4.0f}', fill=YELLOW, font=font(14, 'mono'))
            c.create_text(tx, wy + 18 * s, text='rpm', fill=MUTED, font=font(8, 'normal'))
            c.create_text(tx, wy + 32 * s, text='—' if t is None else f'{t} tk', fill=CYAN,
                          font=font(10, 'mono'))

        # ---- comando actual: flecha (avance) y arco (giro)
        v, w = self.node.v, self.node.w
        if abs(v) > 1e-3:
            L = 70 * s * clamp(v / V_MAX, -1, 1)
            c.create_line(cx, cy, cx, cy - L, fill=CYAN, width=max(3, int(7 * s)), arrow='last',
                          arrowshape=(16 * s, 18 * s, 7 * s))
        if abs(w) > 1e-3:
            R = 36 * s
            ext = 150 * clamp(w / W_MAX, -1, 1)
            c.create_arc(cx - R, cy - R, cx + R, cy + R, start=90, extent=ext,
                         style='arc', outline=ORANGE, width=max(3, int(5 * s)))
        c.create_oval(cx - 5, cy - 5, cx + 5, cy + 5, fill=FG, outline='')

    def zero_ticks(self):
        _, ticks, _, _, _ = self.node.snapshot()
        if ticks:
            self.tick_offset = (list(ticks[:4]) + [0, 0, 0, 0])[:4]
            self.log('Ticks en cero')

    def zero_yaw(self):
        last = self.node.imu_last()
        if last is None:
            self.log('No hay datos de la IMU todavía')
            return
        self.yaw_offset = last[1]
        self.log('Yaw en cero (solo en el panel)')

    # ---------------------------------------------------- ARM
    def _build_arm(self, parent):
        f = panel(parent, 'ARM', ORANGE)

        self.arm_toggle = Toggle(f, 'SERVOS', ORANGE, self.set_servos)
        self.arm_toggle.pack(fill='x', pady=(0, 6))

        self.joints = []
        for name, lo, hi, home in ARM_JOINTS:
            ctl = AngleControl(f, name, lo, hi, home, ORANGE, on_change=self.arm_changed)
            ctl.frame.pack(fill='x')
            self.joints.append(ctl)

        row = tk.Frame(f, bg=PANEL, pady=8)
        row.pack(fill='x')
        flat_button(row, 'HOME', self.arm_home).pack(side='left', expand=True, fill='x', padx=2)
        flat_button(row, 'ABRIR', lambda: self.set_gripper(GRIPPER_OPEN)).pack(
            side='left', expand=True, fill='x', padx=2)
        flat_button(row, 'CERRAR', lambda: self.set_gripper(GRIPPER_CLOSED)).pack(
            side='left', expand=True, fill='x', padx=2)
        flat_button(f, 'SYNC CON POSICIÓN REAL', self.sync_from_state).pack(fill='x', padx=2)

        cam = tk.Frame(f, bg=PANEL2, padx=10, pady=6)
        cam.pack(fill='x', pady=(12, 0))
        self.cam_ctl = AngleControl(cam, 'SERVO CÁMARA', 0, 180, 90, YELLOW,
                                    on_change=self.cam_changed, bg=PANEL2,
                                    show_real=False, presets=CAM_PRESETS)
        self.cam_ctl.frame.pack(fill='x')
        return f

    def set_servos(self, on):
        if on:
            self.send_arm_now()              # se activan en la posición de los controles
        self.node.arm_enable(on)
        self.log('Servos ' + ('HABILITADOS' if on else 'sueltos'))

    def arm_changed(self, _value):
        if not self.arm_toggle.on:
            return                           # sueltos: no mandar (un comando los activaría)
        if self._arm_send_pending:
            self.root.after_cancel(self._arm_send_pending)
        self._arm_send_pending = self.root.after(60, self.send_arm_now)   # limita la tasa

    def send_arm_now(self):
        self._arm_send_pending = None
        self._last_arm_resend = time.time()
        self.node.send_arm([c.get() for c in self.joints])

    def arm_home(self):
        for c, (_, _, _, home) in zip(self.joints, ARM_JOINTS):
            c.set(home)
        self.log('Brazo -> HOME')

    def set_gripper(self, deg):
        self.joints[3].set(deg)

    def sync_from_state(self):
        _, _, _, arm, _ = self.node.snapshot()
        if arm:
            for c, a in zip(self.joints, arm):
                c.set(round(a))

    def cam_changed(self, value):
        # la cámara va por HTTP: se manda cuando el valor deja de cambiar unos 250 ms
        if self._cam_send_pending:
            self.root.after_cancel(self._cam_send_pending)
        self._cam_send_pending = self.root.after(
            250, lambda: self.node.set_cam_servo(self.cam_ctl.get()))

    # ---------------------------------------------------- pie
    def _build_footer(self):
        foot = tk.Frame(self.root, bg=PANEL, padx=12, pady=6)
        foot.pack(side='bottom', fill='x', padx=10, pady=(0, 10))
        tk.Label(foot, text='LOG', bg=PANEL, fg=RED, font=(SANS, 9, 'bold italic')).pack(side='left')
        self.log_label = tk.Label(foot, text='', bg=PANEL, fg=FG, font=(MONO, 10), anchor='w')
        self.log_label.pack(side='left', fill='x', expand=True, padx=10)

    def log(self, text):
        t = time.time() - self.t0
        self.log_label.config(text=f'[{int(t // 60):02d}:{int(t % 60):02d}]  {text}')

    # ---------------------------------------------------- refresco
    def refresh(self):
        us, ticks, rpm, arm, last_rx = self.node.snapshot()
        now = time.time()

        t = now - self.t0
        self.timer_label.config(text=f'SESSION {int(t // 60):02d}:{int(t % 60):02d}')
        connected = bool(last_rx) and now - last_rx < 1.0
        self._light('ESP32', GREEN if connected else RED)
        self._light('DRIVE', CYAN if self.drive_toggle.on else TROUGH)
        self._light('ARM', ORANGE if self.arm_toggle.on else TROUGH)
        last_imu = self.node.imu_last()
        imu_fresh = last_imu is not None and now - last_imu[0] <= IMU_STALE_S
        self._light('IMU', GREEN if imu_fresh else (RED if connected else TROUGH))
        ticks_hist = self.node.ticks_history()
        enc_fresh = bool(ticks_hist) and now - ticks_hist[-1][0] <= ENC_STALE_S
        self._light('ENC', GREEN if enc_fresh else (RED if connected else TROUGH))

        self.g_v.set(self.node.v)
        self.g_w.set(self.node.w)
        self.draw_car(us, ticks, rpm)
        self.sonar.update(self.node.us_history())
        self.imu_strip.update(self.node.imu_history(), self.yaw_offset)
        self.enc_strip.update(ticks_hist, rpm, self.tick_offset)
        self.update_video()

        if arm:
            for c, a in zip(self.joints, arm):
                c.set_real(a)
            if not self._arm_synced:         # al arrancar, los controles toman la posición real
                self.sync_from_state()
                self._arm_synced = True

        # reenvío periódico del brazo: con best effort, si se pierde un comando lo corrige el siguiente
        if (self.arm_toggle.on and not self._arm_send_pending
                and now - self._last_arm_resend > ARM_RESEND_S):
            self.send_arm_now()

        if self.node.cam_result is not None and self.node.cam_result != self._last_cam_result:
            self._last_cam_result = self.node.cam_result
            self.log(self.node.cam_result[1])

        self.root.after(100, self.refresh)

    # ---------------------------------------------------- emergencia / cierre
    def emergency(self):
        self.drive_toggle.set(False)
        self.node.motors_enabled = False
        self.node.stop_motors()
        self.motion_stop()
        self.arm_toggle.set(False)
        self.node.arm_enable(False)
        self.log('■ E-STOP: motores frenados y servos sueltos')

    def on_close(self):
        self.node.motors_enabled = False
        self.node.stop_motors()
        self.node.feed.stop()
        self.root.destroy()


def main(args=None):
    rclpy.init(args=args)
    node = TeleopNode()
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