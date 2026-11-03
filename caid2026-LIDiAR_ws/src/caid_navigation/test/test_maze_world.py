"""Lectura de los .world del equipo y modelo de cámara de la simulación lógica."""

import glob
import math
import os
import random

from caid_navigation.maze_world import (Arrow, CameraModel, DXY, FIRST_CELL, follow_arrows,
                                        load_world, Maze, place_arrows_front, START)
import pytest

WORLDS = sorted(glob.glob(os.path.join(os.path.dirname(__file__), '..', 'worlds', '*.world')))


def step(c, d):
    return (c[0] + DXY[d][0], c[1] + DXY[d][1])


@pytest.mark.parametrize('path', WORLDS)
def test_world_structure(path):
    m = load_world(path)
    assert abs(m.pitch - 0.40) < 1e-3                     # grilla final: 0.38 libre + 0.02
    assert m.is_open(START, FIRST_CELL)
    assert sorted(m.cubes.values()) == ['blue', 'green', 'red']
    assert set(m.deposits) == {'blue', 'green', 'red'}
    # los cubos y casi todas las celdas se alcanzan desde el inicio
    seen, todo = {START}, [START]
    while todo:
        c = todo.pop()
        for d in range(4):
            n = step(c, d)
            if n in m.cells and n not in seen and m.is_open(c, n):
                seen.add(n)
                todo.append(n)
    # (caid_laberinto_1 tiene 2 celdas encerradas: el probador del equipo también las marca)
    assert set(m.cubes) <= seen and len(seen) >= len(m.cells) - 2
    assert START not in m.cubes and not (set(m.cubes) & m.solid)


@pytest.mark.parametrize('path', WORLDS)
def test_arrows_are_on_real_walls_and_point_along_the_path(path):
    m = load_world(path)
    assert m.arrows
    for a in m.arrows:
        assert a.points is not None and a.tilt_deg <= 30.5
        assert not m.is_open(a.cell, step(a.cell, a.wall)), a.name     # hay pared ahí
        # el generador la cuelga en la bifurcación o en la celda siguiente del camino:
        # desde una de las dos se puede avanzar hacia donde apunta
        prev = step(a.cell, (a.points + 2) % 4)
        assert m.is_open(a.cell, step(a.cell, a.points)) or m.is_open(prev, a.cell), a.name


def _corridor(arrow_wall, arrow_points, length=4, block=None):
    """Pasillo recto hacia el norte de 'length' celdas con una flecha en la última."""
    cells = {START} | {(0, y) for y in range(1, length + 1)}
    passages = {((0, y), (0, y + 1)) for y in range(0, length)}
    if block is not None:
        passages.discard(((0, block), (0, block + 1)))
    m = Maze(pitch=0.34, cells=cells, passages=passages)
    end = (0, length)
    cx, cy = m.center(end)
    dx, dy = DXY[arrow_wall]
    pos = (cx + dx * 0.16, cy + dy * 0.16)
    m.arrows.append(Arrow('a', 'red', end, arrow_wall, arrow_points, 1, pos, 0.0))
    return m


def test_camera_reads_an_arrow_on_the_wall_in_front():
    m = _corridor(arrow_wall=0, arrow_points=1, length=3)       # pared norte, de frente
    assert m.visible_arrows((0, 2), 0)                          # 0.43 m adelante
    assert not m.visible_arrows((0, 2), 2)                      # mirando para atrás
    assert not m.visible_arrows((0, 0), 0)                      # 1.11 m: fuera de alcance


def test_camera_does_not_read_a_side_wall_arrow_at_grazing_angle():
    m = _corridor(arrow_wall=1, arrow_points=0, length=3)       # pared este, lateral
    assert not m.visible_arrows((0, 2), 0)
    assert not m.visible_arrows((0, 1), 0)
    wide = CameraModel(hfov_deg=120.0, max_incidence_deg=89.0)
    assert m.visible_arrows((0, 2), 0, wide)                    # una cámara ideal sí


def test_walls_block_the_line_of_sight():
    m = _corridor(arrow_wall=0, arrow_points=1, length=3, block=2)   # pared entre 2 y 3
    assert not m.visible_arrows((0, 2), 0)


def test_follow_arrows_in_a_t_junction():
    # inicio -> (0,1) -> (0,2) T: izquierda (-1,2) con el cubo, derecha (1,2)
    cells = {START, (0, 1), (0, 2), (-1, 2), (1, 2)}
    passages = {(START, (0, 1)), ((0, 1), (0, 2)), ((0, 2), (-1, 2)), ((0, 2), (1, 2))}
    m = Maze(pitch=0.34, cells=cells, passages=passages, cubes={(-1, 2): 'red'})
    cx, cy = m.center((0, 2))
    m.arrows.append(Arrow('a', 'red', (0, 2), 0, 3, 1, (cx, cy + 0.16), 0.0))   # apunta oeste
    ok, path, note = follow_arrows(m, 'red')
    assert ok, note
    assert path[-1] == (-1, 2)
    m.arrows[0] = Arrow('a', 'red', (0, 2), 0, 1, 1, (cx, cy + 0.16), 0.0)      # apunta este
    ok, _, note = follow_arrows(m, 'red')
    assert not ok and 'callejón' in note


@pytest.mark.parametrize('path', WORLDS)
def test_front_layout_follows_the_rules(path):
    m = load_world(path)
    place_arrows_front(m)
    assert m.arrows
    for a in m.arrows:
        assert not m.is_open(a.cell, step(a.cell, a.wall))          # sobre una pared real
        assert m.is_open(a.cell, step(a.cell, a.points))            # apunta a un paso
        assert len(m.neighbors(a.cell)) >= 3                        # en una bifurcación
        goal = next(c for c, col in m.cubes.items() if col == a.color)
        path_ = m.shortest_path(START, goal)
        i = path_.index(a.cell)
        assert path_[i + 1] == step(a.cell, a.points)               # hacia el cubo
        arrive = DXY.index((a.cell[0] - path_[i - 1][0], a.cell[1] - path_[i - 1][1]))
        assert (a.mount == 'frente') == (a.wall == arrive)          # enfrente al llegar


@pytest.mark.parametrize('path', WORLDS)
def test_arrow_cell_recovers_the_owner_cell_from_a_noisy_position(path):
    # navigation_node ubica cada flecha en la grilla a partir de su posición en
    # base_link: desde toda pose donde la cámara la ve, con 8 % de error de
    # distancia y robot corrido a lo largo de la celda, tiene que dar su celda.
    nav = pytest.importorskip('caid_navigation.navigation_node')
    m = load_world(path)
    place_arrows_front(m)
    rng = random.Random(3)
    P = m.pitch
    checked = 0
    for c in m.cells:
        for h in range(4):
            for a in m.visible_arrows(c, h):
                for _ in range(3):
                    off = rng.uniform(0.0, 0.3) * P
                    gain = 1.0 + rng.uniform(-0.08, 0.08)
                    rx = c[0] * P + DXY[h][0] * off
                    ry = c[1] * P + DXY[h][1] * off
                    vx, vy = a.pos[0] - rx, a.pos[1] - ry
                    yaw = math.pi / 2 - h * math.pi / 2
                    x = gain * (math.cos(yaw) * vx + math.sin(yaw) * vy)
                    y = gain * (-math.sin(yaw) * vx + math.cos(yaw) * vy)
                    assert nav.arrow_cell(c, h, off, P, x, y) == a.cell, (c, h, a.name)
                    checked += 1
    assert checked > 50
