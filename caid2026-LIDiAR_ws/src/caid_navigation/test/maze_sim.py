"""
Simulador mínimo de laberinto de grilla para probar el núcleo de decisión.

Celdas (x, y); rumbo 0 = +x, 1 = +y, 2 = -x, 3 = -y (igual que topo_map).
El robot avanza celda a celda; cuando la celda no es un pasillo recto
(abierta exactamente adelante y atrás), es una intersección y se le pregunta
al Explorer. Se puede agregar ruido a la distancia y al rumbo.
"""

import math
import random

from caid_navigation.explorer import Explorer, STOP
from caid_navigation.topo_map import FORWARD, LEFT, rel_to_abs, RIGHT

STEP = {0: (1, 0), 1: (0, 1), 2: (-1, 0), 3: (0, -1)}


class Maze:

    def __init__(self, w, h, passages, start=(-1, 0), entry=(0, 0)):
        self.w, self.h = w, h
        self.open = {frozenset(p) for p in passages}
        self.open.add(frozenset((start, entry)))
        self.start = start

    def is_open(self, cell, d):
        nx, ny = cell[0] + STEP[d][0], cell[1] + STEP[d][1]
        return frozenset((cell, (nx, ny))) in self.open

    def neighbor(self, cell, d):
        return (cell[0] + STEP[d][0], cell[1] + STEP[d][1])

    def cells(self):
        return {(x, y) for x in range(self.w) for y in range(self.h)}

    def corridor_length(self):
        return len(self.open)


def random_maze(w, h, extra_openings, seed):
    """Laberinto perfecto por DFS + paredes quitadas al azar (crea islas/lazos)."""
    rnd = random.Random(seed)
    seen, stack, passages = {(0, 0)}, [(0, 0)], set()
    while stack:
        c = stack[-1]
        nbrs = [(c[0] + dx, c[1] + dy) for dx, dy in STEP.values()]
        nbrs = [n for n in nbrs if 0 <= n[0] < w and 0 <= n[1] < h and n not in seen]
        if not nbrs:
            stack.pop()
            continue
        n = rnd.choice(nbrs)
        passages.add(frozenset((c, n)))
        seen.add(n)
        stack.append(n)
    walls = []
    for x in range(w):
        for y in range(h):
            for n in ((x + 1, y), (x, y + 1)):
                if n[0] < w and n[1] < h and frozenset(((x, y), n)) not in passages:
                    walls.append(frozenset(((x, y), n)))
    rnd.shuffle(walls)
    passages.update(walls[:extra_openings])
    return Maze(w, h, passages)


def run(maze, explorer=None, cell=0.30, dist_noise=0.0, yaw_noise_deg=0.0,
        seed=0, max_decisions=500, arrows=None, stop_when=None):
    """Corre la exploración. Devuelve (decisiones, celdas visitadas, metros, explorer, celda)."""
    rnd = random.Random(seed)
    ex = explorer or Explorer()
    ex.start(0.0)
    pos, h = maze.start, 0
    visited, meters = set(), 0.0
    for k in range(max_decisions):
        # avanzar hasta la próxima celda que no sea pasillo recto
        n_cells = 0
        while True:
            assert maze.is_open(pos, h), f'el robot chocó en {pos} rumbo {h}'
            pos = maze.neighbor(pos, h)
            n_cells += 1
            visited.add(pos)
            if arrows and pos in arrows:
                pass
            straight = (maze.is_open(pos, h) and maze.is_open(pos, (h + 2) % 4)
                        and not maze.is_open(pos, (h + 1) % 4)
                        and not maze.is_open(pos, (h + 3) % 4))
            if not straight:
                break
        dist = n_cells * cell * (1 + rnd.gauss(0, dist_noise))
        meters += n_cells * cell
        yaw = h * math.pi / 2 + math.radians(rnd.gauss(0, yaw_noise_deg))
        # flechas: se "ven" al llegar a la intersección (están en la pared de enfrente)
        if arrows and pos in arrows:
            color, absdir, length = arrows[pos]
            rel = {0: FORWARD, 1: LEFT, 3: RIGHT}.get((absdir - h) % 4)
            if rel is not None:
                ex.on_arrow(color, rel, length, 0.9, yaw)
        d = ex.on_junction(yaw, maze.is_open(pos, h), maze.is_open(pos, (h + 1) % 4),
                           maze.is_open(pos, (h + 3) % 4), dist)
        if d.action == STOP or (stop_when and stop_when(pos)):
            return k + 1, visited, meters, ex, pos
        h = rel_to_abs(h, d.action)
    raise AssertionError('no terminó')


def wall_follower(maze, max_steps=2000):
    """Regla de la mano izquierda, para comparar."""
    pos, h, visited = maze.start, 0, set()
    for _ in range(max_steps):
        for turn in (1, 0, 3, 2):            # izquierda, adelante, derecha, atrás
            d = (h + turn) % 4
            if maze.is_open(pos, d):
                h = d
                break
        pos = maze.neighbor(pos, h)
        if pos == maze.start:
            return visited
        visited.add(pos)
    return visited
