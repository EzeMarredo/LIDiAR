"""
Laberintos de Gazebo (.world de caid_04_a_world.py) para la simulación lógica.

Lee el SDF que genera el script del equipo y lo pasa a las coordenadas de
navigation_node: celdas enteras, START = (0, 0) afuera del laberinto, la celda
de la entrada en (0, 1) y rumbo 0 = hacia adentro (+y).

    fila r, columna c del .world  ->  (x, y) = (c - c_entrada, R - r)

Además modela qué flechas ve la cámara desde una celda y un rumbo. La cámara
real lee una flecha solo si (medido en la pista con las flechas de PLA):
    - está dentro del campo visual horizontal (OV3660 calibrada: ~46 grados),
    - a menos de ~0.9 m,
    - vista con un ángulo de incidencia de hasta ~40 grados respecto de la
      normal de la pared (más oblicua, la forma se comprime demasiado),
    - y ninguna pared se interpone.
Sin ROS: se testea con pytest y sirve de auditoría (python3 -m
caid_navigation.maze_world <archivo.world> [--frente]).

Flechas según el reglamento (place_arrows_front): en cada bifurcación del camino
más corto del inicio a cada cubo, en la pared que el robot tiene ENFRENTE al
llegar (la T típica: hay que elegir izquierda o derecha mirando la flecha de
frente). Si en esa bifurcación se puede seguir recto (no hay pared enfrente), va
en la pared lateral cerrada. Las de varios colores en la misma pared se
corren a lo largo de ella, como en caid_04_a_world.py.
"""

from collections import deque
from dataclasses import dataclass, field
import math
import re
import sys
from typing import Dict, List, Optional, Set, Tuple
import xml.etree.ElementTree as ET

Cell = Tuple[int, int]
DXY = ((0, 1), (1, 0), (0, -1), (-1, 0))     # rumbo 0 = norte (+y), 1 = este (+x)
START = (0, 0)
NESO = 'NESO'                                # nombres de los rumbos 0-3
FIRST_CELL = (0, 1)
COLOR_NAMES = {'rojo': 'red', 'verde': 'green', 'azul': 'blue'}
BODY_LENGTHS = {1: 0.030, 2: 0.060, 3: 0.100}
WALL_HALF_THICKNESS = 0.01                   # la flecha está sobre la cara de la pared
ARROW_SEP = 0.085                            # m entre flechas que comparten pared


@dataclass
class Arrow:
    name: str
    color: str                 # red | green | blue
    cell: Cell                 # celda en cuya pared está
    wall: int                  # lado de esa celda (rumbo 0-3) donde está la pared
    points: Optional[int]      # rumbo absoluto al que apunta (None: vertical)
    length_class: int          # 1 / 2 / 3
    pos: Tuple[float, float]   # centro en metros (frame de navegación)
    tilt_deg: float
    mount: str = ''            # 'frente' | 'lateral' (place_arrows_front), '' = del .world


@dataclass
class CameraModel:
    hfov_deg: float = 46.0
    max_range: float = 0.9
    max_incidence_deg: float = 40.0
    cam_x: float = 0.07        # cámara adelante del centro del robot


@dataclass
class Maze:
    pitch: float                                   # m entre centros de celda
    cells: Set[Cell]
    passages: Set[Tuple[Cell, Cell]]
    cubes: Dict[Cell, str] = field(default_factory=dict)
    arrows: List[Arrow] = field(default_factory=list)
    deposits: Dict[str, Tuple[float, float]] = field(default_factory=dict)
    solid: Set[Cell] = field(default_factory=set)  # islas (para dibujarlas)
    name: str = ''
    # fake_maze lo activa: la pose es discreta y las flechas no cambian, así que la
    # visibilidad se calcula una vez por (celda, rumbo). Si se cambian las flechas a
    # mano hay que vaciar _vis (place_arrows_front lo hace).
    cache_visibility: bool = False

    # ---------------- grafo ----------------
    def is_open(self, a: Cell, b: Cell) -> bool:
        return (a, b) in self.passages or (b, a) in self.passages

    def center(self, c: Cell) -> Tuple[float, float]:
        return c[0] * self.pitch, c[1] * self.pitch

    def neighbors(self, c: Cell) -> List[Cell]:
        return [n for n in ((c[0] + dx, c[1] + dy) for dx, dy in DXY) if self.is_open(c, n)]

    def shortest_path(self, a: Cell, b: Cell) -> Optional[List[Cell]]:
        prev = {a: None}
        q = deque([a])
        while q:
            c = q.popleft()
            if c == b:
                path = []
                while c is not None:
                    path.append(c)
                    c = prev[c]
                return path[::-1]
            for n in self.neighbors(c):
                if n not in prev:
                    prev[n] = c
                    q.append(n)
        return None

    def walls(self) -> List[Tuple[Tuple[float, float], Tuple[float, float]]]:
        """Segmentos de pared (para la línea de visión), sin la boca de la entrada."""
        out = []
        h = self.pitch / 2.0
        for c in self.cells:
            if c == START:
                continue
            cx, cy = self.center(c)
            for d, (dx, dy) in enumerate(DXY):
                n = (c[0] + dx, c[1] + dy)
                if self.is_open(c, n):
                    continue
                mx, my = cx + dx * h, cy + dy * h
                ex, ey = -dy * h, dx * h                # medio segmento a lo largo
                out.append(((mx - ex, my - ey), (mx + ex, my + ey)))
        return out

    # ---------------- cámara ----------------
    def visible_arrows(self, cell: Cell, heading: int,
                       cam: Optional[CameraModel] = None) -> List[Arrow]:
        cam = cam or CameraModel()
        if not self.cache_visibility:
            return self._visible_arrows(cell, heading, cam)
        key = (cell, heading % 4, cam.hfov_deg, cam.max_range, cam.max_incidence_deg, cam.cam_x)
        cache = self.__dict__.setdefault('_vis', {})
        if key not in cache:
            cache[key] = self._visible_arrows(cell, heading, cam)
        return cache[key]

    def _visible_arrows(self, cell: Cell, heading: int, cam: CameraModel) -> List[Arrow]:
        walls = self._walls_cache()
        hx, hy = DXY[heading % 4]
        cx, cy = self.center(cell)
        px, py = cx + hx * cam.cam_x, cy + hy * cam.cam_x
        out = []
        for a in self.arrows:
            vx, vy = a.pos[0] - px, a.pos[1] - py
            dist = math.hypot(vx, vy)
            if dist < 1e-6 or dist > cam.max_range:
                continue
            bearing = math.degrees(math.acos(max(-1.0, min(1.0, (vx * hx + vy * hy) / dist))))
            if bearing > cam.hfov_deg / 2.0:
                continue
            nx, ny = (-DXY[a.wall][0], -DXY[a.wall][1])     # normal: de la pared a la celda
            cos_inc = (-vx * nx - vy * ny) / dist
            if cos_inc <= 0.0:
                continue                                     # la ve de atrás
            if math.degrees(math.acos(min(1.0, cos_inc))) > cam.max_incidence_deg:
                continue
            # línea de visión: se corta 1 cm antes (la flecha está sobre su pared)
            end = (a.pos[0] - vx / dist * 0.01, a.pos[1] - vy / dist * 0.01)
            if any(_cross((px, py), end, w0, w1) for w0, w1 in walls):
                continue
            out.append(a)
        return out

    def _walls_cache(self):
        if not hasattr(self, '_walls'):
            self._walls = self.walls()
        return self._walls


def place_arrows_front(maze: Maze) -> List[str]:
    """
    Reemplaza las flechas del laberinto por las del reglamento (ver arriba).

    Devuelve avisos (bifurcaciones del camino donde no hay dónde colgar la flecha:
    un cruce de cuatro salidas).
    """
    notes, arrows, per_wall = [], [], {}
    for goal, color in sorted(maze.cubes.items(), key=lambda kv: kv[1]):
        path = maze.shortest_path(START, goal)
        if path is None:
            notes.append(f'el cubo {color} en {goal} no es alcanzable')
            continue
        dirs = [DXY.index((b[0] - a[0], b[1] - a[1])) for a, b in zip(path, path[1:])]
        for i in range(1, len(path) - 1):
            c = path[i]
            if len(maze.neighbors(c)) < 3:          # la entrada (START) cuenta como salida
                continue
            d_in, d_out = dirs[i - 1], dirs[i]
            ahead = (c[0] + DXY[d_in][0], c[1] + DXY[d_in][1])
            mount = 'frente'
            if not maze.is_open(c, ahead):
                wall = d_in                          # pared de enfrente (la T)
            else:
                mount = 'lateral'
                lat = [w for w in ((d_in + 1) % 4, (d_in + 3) % 4)
                       if not maze.is_open(c, (c[0] + DXY[w][0], c[1] + DXY[w][1]))]
                if not lat:
                    notes.append(f'flecha {color} en {c}: cruce sin pared, se omite')
                    continue
                wall = lat[0]
            j = i
            while j < len(dirs) and dirs[j] == d_out:   # tramos rectos que siguen
                j += 1
            k = per_wall.get((c, wall), 0)
            per_wall[(c, wall)] = k + 1
            off = (0.0, ARROW_SEP, -ARROW_SEP)[k % 3]
            cx, cy = maze.center(c)
            dx, dy = DXY[wall]
            r = maze.pitch / 2.0 - WALL_HALF_THICKNESS
            pos = (cx + dx * r - dy * off, cy + dy * r + dx * off)
            arrows.append(Arrow(f'arrow_{color}_{c[0]}_{c[1]}', color, c, wall, d_out,
                                min(3, j - i), pos, 0.0, mount))
    maze.arrows = arrows
    maze.__dict__.pop('_vis', None)
    return notes


def _cross(p, q, a, b) -> bool:
    """Indica si los segmentos pq y ab se cortan (sin contar tocar en un extremo)."""
    def orient(u, v, w):
        return (v[0] - u[0]) * (w[1] - u[1]) - (v[1] - u[1]) * (w[0] - u[0])
    d1, d2 = orient(a, b, p), orient(a, b, q)
    d3, d4 = orient(p, q, a), orient(p, q, b)
    return d1 * d2 < 0 and d3 * d4 < 0


# ============================================================ lectura del SDF
def _floats(txt, n=6):
    v = [float(x) for x in (txt or '').split()]
    return v + [0.0] * (n - len(v))


def _rot(roll, pitch, yaw):
    """Matriz de rotación SDF, Rz(yaw) Ry(pitch) Rx(roll), por filas."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def _pieces(model):
    base = _floats(model.findtext('pose'))
    out = []
    for link in model.findall('link'):
        lp = _floats(link.findtext('pose'))
        pose = [base[i] + lp[i] for i in range(6)]
        geo = link.find('visual/geometry')
        piece = {'pos': pose[:3], 'R': _rot(*pose[3:])}
        if geo is not None and geo.find('box') is not None:
            piece['size'] = _floats(geo.findtext('box/size'), 3)
        out.append(piece)
    return out


def load_world(path: str) -> Maze:
    text = open(path, encoding='utf-8').read()
    m = re.search(r'Laberinto (\d+)x(\d+) celdas', text)
    if not m:
        raise ValueError(f'{path}: no parece un .world de caid_04_a_world.py')
    R, C = int(m.group(1)), int(m.group(2))
    models = {mod.get('name'): _pieces(mod) for mod in ET.fromstring(text).iter('model')}

    east = next(v for k, v in models.items() if k.startswith('wall_east'))
    P = east[0]['pos'][0] / C                       # paso entre ejes de pared

    def cxw(c):
        return (c + 0.5) * P

    def cyw(r):
        return (R - r - 0.5) * P

    H = [[False] * C for _ in range(R + 1)]          # línea horizontal k (0 = norte)
    V = [[False] * (C + 1) for _ in range(R)]        # línea vertical k (0 = oeste)
    solid = set()
    for name, pcs in models.items():
        if not pcs or 'size' not in pcs[0]:
            continue
        (x, y, _), (sx, sy, _) = pcs[0]['pos'], pcs[0]['size']
        if name.startswith('wall'):
            if sx > sy:
                k = round(R - y / P)
                for c in range(C):
                    if x - sx / 2 < cxw(c) < x + sx / 2:
                        H[k][c] = True
            else:
                k = round(x / P)
                for r in range(R):
                    if y - sy / 2 < cyw(r) < y + sy / 2:
                        V[r][k] = True
        elif name.startswith(('island', 'solid')):
            for r in range(R):
                for c in range(C):
                    if abs(cxw(c) - x) < sx / 2 and abs(cyw(r) - y) < sy / 2:
                        solid.add((r, c))

    openings = ([('N', c) for c in range(C) if not H[0][c]]
                + [('S', c) for c in range(C) if not H[R][c]]
                + [('W', r) for r in range(R) if not V[r][0]]
                + [('E', r) for r in range(R) if not V[r][C]])
    if len(openings) != 1 or openings[0][0] != 'S':
        raise ValueError(f'{path}: se espera una sola entrada, en el borde sur '
                         f'(encontradas: {openings})')
    c0 = openings[0][1]

    def to_nav(r, c) -> Cell:
        return (c - c0, R - r)

    def nav_xy(x, y) -> Tuple[float, float]:
        return x - (c0 + 0.5) * P, y + 0.5 * P

    def cell_of(x, y) -> Optional[Cell]:
        r, c = R - 1 - int(y // P), int(x // P)
        return to_nav(r, c) if 0 <= r < R and 0 <= c < C else None

    cells: Set[Cell] = {START}
    passages: Set[Tuple[Cell, Cell]] = {(START, FIRST_CELL)}
    for r in range(R):
        for c in range(C):
            if (r, c) in solid:
                continue
            cells.add(to_nav(r, c))
            if c + 1 < C and not V[r][c + 1] and (r, c + 1) not in solid:
                passages.add((to_nav(r, c), to_nav(r, c + 1)))
            if r + 1 < R and not H[r + 1][c] and (r + 1, c) not in solid:
                passages.add((to_nav(r, c), to_nav(r + 1, c)))

    maze = Maze(pitch=P, cells=cells, passages=passages,
                solid={to_nav(r, c) for r, c in solid},
                name=path.rsplit('/', 1)[-1])
    for name, pcs in models.items():
        parts = name.split('_')
        if name.startswith('cube_') and parts[1] in COLOR_NAMES:
            cell = cell_of(*pcs[0]['pos'][:2])
            if cell is not None:
                maze.cubes[cell] = COLOR_NAMES[parts[1]]
        elif name.startswith('deposito_') and parts[-1] in COLOR_NAMES:
            maze.deposits[COLOR_NAMES[parts[-1]]] = nav_xy(*pcs[0]['pos'][:2])
        elif name.startswith('arrow_') and parts[1] in COLOR_NAMES:
            a = _arrow(name, COLOR_NAMES[parts[1]], pcs, cell_of, nav_xy)
            if a is not None:
                maze.arrows.append(a)
    return maze


def _arrow(name, color, pcs, cell_of, nav_xy) -> Optional[Arrow]:
    body = pcs[0]
    Rm = body['R']
    d = [Rm[i][0] for i in range(3)]                 # eje x local: hacia la punta
    n = [Rm[i][2] for i in range(3)]                 # eje z local: normal hacia el pasillo
    x, y, _ = body['pos']
    cell = cell_of(x + 0.05 * n[0], y + 0.05 * n[1])
    if cell is None or abs(n[2]) > 0.5:
        return None                                  # en el piso o afuera: no aplica
    wall = min(range(4), key=lambda k: DXY[k][0] * n[0] + DXY[k][1] * n[1])
    horiz = math.hypot(d[0], d[1])
    points = None
    if horiz > 0.5:
        points = (1 if d[0] > 0 else 3) if abs(d[0]) > abs(d[1]) else (0 if d[1] > 0 else 2)
    L = body['size'][0] if 'size' in body else 0.0
    klass = min(BODY_LENGTHS, key=lambda k: abs(BODY_LENGTHS[k] - L))
    tilt = math.degrees(math.asin(min(1.0, abs(d[2]))))
    return Arrow(name, color, cell, wall, points, klass, nav_xy(x, y), tilt)


# ============================================================ auditoría
def follow_arrows(maze: Maze, color: str, cam: Optional[CameraModel] = None,
                  max_steps: int = 400):
    """
    Robot que solo sigue flechas de su color, viendo con el modelo de cámara.

    Imita a navigation_node: las flechas vistas en el camino quedan pendientes y
    se usan en la próxima bifurcación (o pared de frente); en un pasillo sin
    opciones sigue de largo. Devuelve (llegó, camino, nota).
    """
    cam = cam or CameraModel()
    goal = next((c for c, col in maze.cubes.items() if col == color), None)
    if goal is None:
        return False, [], f'no hay cubo {color}'
    cur, h, pending = START, 0, None                 # arranca afuera, mirando hacia adentro
    path, seen_states = [cur], set()
    for _ in range(max_steps):
        if cur == goal:
            return True, path, ''
        for a in maze.visible_arrows(cur, h, cam):
            if a.color == color and a.points is not None:
                pending = a.points
        if (cur, h, pending) in seen_states:
            return False, path, f'ciclo en {cur}'
        seen_states.add((cur, h, pending))
        back = (h + 2) % 4
        opts = [d for d in range(4) if d != back
                and maze.is_open(cur, (cur[0] + DXY[d][0], cur[1] + DXY[d][1]))]
        if not opts:
            return False, path, f'callejón en {cur} sin el cubo'
        if len(opts) > 1:                            # bifurcación: decide la flecha
            if pending is None:
                names = ''.join(NESO[d] for d in opts)
                return False, path, (f'bifurcación en {cur} sin flecha {color} visible '
                                     f'(opciones {names})')
            if pending not in opts:
                return False, path, f'la flecha {color} en {cur} apunta a una pared'
            d, pending = pending, None
        else:
            d = opts[0]
        h = d
        cur = (cur[0] + DXY[d][0], cur[1] + DXY[d][1])
        path.append(cur)
    return False, path, 'demasiados pasos'


def audit(maze: Maze, cam: Optional[CameraModel] = None) -> List[str]:
    """
    Desde qué celdas y rumbos ve la cámara cada flecha.

    El robot decide en el centro de cada celda mirando hacia adelante, así que
    una flecha que no se ve desde ninguna pose de avance no existe para él.
    """
    cam = cam or CameraModel()
    lines = []
    for a in maze.arrows:
        poses = [(c, h) for c in maze.cells for h in range(4)
                 if a in maze.visible_arrows(c, h, cam)]
        where = ', '.join(f'{c}{NESO[h]}' for c, h in sorted(poses)[:4])
        to = 'vertical' if a.points is None else 'apunta ' + NESO[a.points]
        tag = 'OK   ' if poses else 'NUNCA'
        lines.append(f'{tag} {a.name:24s} {a.color:5s} '
                     f'celda {a.cell} pared {NESO[a.wall]} {to}: '
                     f'{len(poses)} poses {where}')
    return lines


def main(argv=None):
    argv = argv if argv is not None else sys.argv[1:]
    if not argv:
        print('uso: python3 -m caid_navigation.maze_world <laberinto.world> '
              '[--incidencia 40] [--alcance 0.9] [--frente]')
        return 2
    cam = CameraModel()
    if '--incidencia' in argv:
        cam.max_incidence_deg = float(argv[argv.index('--incidencia') + 1])
    if '--alcance' in argv:
        cam.max_range = float(argv[argv.index('--alcance') + 1])
    for path in [a for a in argv if a.endswith('.world')]:
        maze = load_world(path)
        if '--frente' in argv:
            for note in place_arrows_front(maze):
                print('  AVISO: ' + note)
        lines = audit(maze, cam)
        never = sum(ln.startswith('NUNCA') for ln in lines)
        print(f'== {maze.name}: {len(maze.cells) - 1} celdas, {len(maze.solid)} de islas, '
              f'paso {maze.pitch:.3f} m, '
              f'{len(maze.arrows)} flechas, {never} invisibles para la cámara '
              f'(FOV {cam.hfov_deg:.0f}°, alcance {cam.max_range} m, '
              f'incidencia <= {cam.max_incidence_deg:.0f}°)')
        for ln in lines:
            print('  ' + ln)
        for color in sorted(set(maze.cubes.values())):
            ok, path, note = follow_arrows(maze, color, cam)
            print(f'  -> siguiendo solo flechas {color}: '
                  + (f'llega al cubo en {len(path) - 1} pasos' if ok else f'NO LLEGA: {note}'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
