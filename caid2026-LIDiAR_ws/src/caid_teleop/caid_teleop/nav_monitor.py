#!/usr/bin/env python3
"""
Panel de la navegación autónoma del Armadillo (CAID 2026), estilo teleop_gui.

Muestra lo que hace el robot solo: cámara con las detecciones, mapa del laberinto
que arma la navegación (celdas, paredes, flechas, cubos, dónde cree que está),
estado de la misión y de la navegación con el motivo de cada decisión, lo que
manda a los motores (/cmd_vel), ultrasónicos e IMU, y un registro de eventos.

Desde el panel se arranca y se frena la misión, o se le dan órdenes sueltas a la
navegación (explorar, volver, frenar). No publica /cmd_vel: se puede usar con la
navegación corriendo (a diferencia de teleop_gui).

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

from caid_interfaces.msg import (ArrowDetectionArray, CubeDetection, MissionState,
                                 NavCommand, NavStatus)
from caid_teleop.teleop_gui import (BG, clamp, CYAN, FG, flat_button, Gauge, GREEN, GRID,
                                    ImuStrip, MONO, MUTED, ORANGE, PANEL, panel, PANEL2,
                                    RED, SANS, SonarStrip, TROUGH, YELLOW)
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage, Image, Imu
from std_msgs.msg import Empty, Float32MultiArray, String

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
NAV_COLORS = {0: MUTED, 1: CYAN, 2: YELLOW, 3: CYAN, 4: CYAN, 5: GREEN, 6: GREEN, 7: GREEN,
              8: RED, 9: ORANGE, 10: RED, 11: YELLOW}
MIS_NAMES = {0: 'IDLE', 1: 'EXPLORAR', 2: 'ACERCARSE', 3: 'AGARRAR', 4: 'LLEVAR',
             5: 'DEJAR', 6: 'VOLVER', 7: 'TERMINADA', 255: 'ERROR'}
MIS_COLORS = {0: MUTED, 1: CYAN, 2: YELLOW, 3: ORANGE, 4: CYAN, 5: ORANGE, 6: CYAN,
              7: GREEN, 255: RED}
CUBE_COLORS = {'red': '#ff3b3b', 'green': '#2ee86b', 'blue': '#3b8bff', '': MUTED}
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
        self.cube = None                  # (t, CubeDetection)
        self.arrows = (0.0, [])
        self.img = {'debug': None, 'raw': None}    # fuente -> (t, n, datos)
        self.frames = {'debug': 0, 'raw': 0}

        self.create_subscription(Float32MultiArray, '/ultrasonic', self._on_us, qos)
        self.create_subscription(Imu, '/imu', self._on_imu, qos)
        self.create_subscription(Twist, '/cmd_vel', self._on_cmd, 10)
        self.create_subscription(NavStatus, '/navigation/status', self._on_nav, 10)
        self.create_subscription(String, '/navigation/map', self._on_map, 10)
        self.create_subscription(MissionState, '/mission/state', self._on_mis, 10)
        self.create_subscription(CubeDetection, '/perception/cube', self._on_cube, 10)
        self.create_subscription(ArrowDetectionArray, '/perception/arrows', self._on_arrows, 10)
        # RELIABLE: la imagen sin comprimir (~900 KB) en best effort se pierde entera
        # si se pierde un fragmento (llegaba a 0.9 fps con la percepción a ~7)
        self.create_subscription(Image, '/perception/debug_image', self._on_debug,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        self.create_subscription(CompressedImage, '/camera/image_raw/compressed',
                                 self._on_raw, qos)

        self.pub_nav = self.create_publisher(NavCommand, '/navigation/command', 10)
        self.pub_start = self.create_publisher(Empty, '/mission/start', 10)
        self.pub_stop = self.create_publisher(Empty, '/mission/stop', 10)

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
                    'cmd': self.cmd, 'cube': self.cube, 'arrows': self.arrows,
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

        s = panel(col, 'SENSORES', GREEN)
        s.pack(fill='both', expand=True, pady=(8, 0))
        self.sonar = SonarStrip(s)
        self.sonar.frame.pack(fill='x')
        self.imu_strip = ImuStrip(s, self.zero_yaw)
        self.imu_strip.frame.pack(fill='x', pady=(10, 0))
        self.link_info = tk.Label(s, text='', bg=PANEL, fg=MUTED, font=(MONO, 9),
                                  justify='left', anchor='w')
        self.link_info.pack(fill='x', pady=(8, 0))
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

        v, w = snap['cmd'] if fresh('cmd') else (0.0, 0.0)
        self.g_v.set(v)
        self.g_w.set(w)
        self.sonar.update(snap['us'])
        self.imu_strip.update(snap['imu'], self.yaw_offset)

        ages = []
        for key, name in (('us', 'US'), ('imu', 'IMU'), ('cmd', 'cmd_vel'),
                          ('nav', 'nav'), ('map', 'mapa'), ('mis', 'misión')):
            t = snap['t'].get(key)
            ages.append(f'{name} ' + ('—' if t is None else f'{clamp(now - t, 0, 99):.1f}s'))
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
