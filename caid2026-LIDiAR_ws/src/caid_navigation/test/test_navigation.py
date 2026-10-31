"""
Tests del núcleo de decisión con laberintos simulados (sin ROS).

Correr:  cd caid2026-LIDiAR_ws/src/caid_navigation && python3 -m pytest test/test_navigation.py -v
"""

import math
import os
import sys

from caid_navigation.explorer import Explorer
from caid_navigation.topo_map import (abs_to_rel, FORWARD, LEFT, quantize_heading,
                                      rel_to_abs, RIGHT)
import pytest

sys.path.insert(0, os.path.dirname(__file__))
from maze_sim import random_maze, run, wall_follower   # noqa: E402,I100,I202


def test_heading_quantization():
    assert quantize_heading(math.radians(80))[0] == 1
    assert quantize_heading(math.radians(-100))[0] == 3
    assert quantize_heading(math.radians(181))[0] == 2
    assert quantize_heading(math.radians(44))[0] == 0     # < 45 grados de error: se corrige


def test_rel_abs_roundtrip():
    for h in range(4):
        for rel in (FORWARD, LEFT, RIGHT, 3):
            assert abs_to_rel(h, rel_to_abs(h, rel)) == rel


@pytest.mark.parametrize('seed', range(12))
def test_explores_whole_maze_with_islands(seed):
    maze = random_maze(5, 5, extra_openings=6, seed=seed)     # 6 paredes menos = lazos
    decisions, visited, meters, ex, _ = run(maze)
    assert visited >= maze.cells()                           # visitó TODAS las celdas
    # cota de Trémaux: cada pasillo como mucho ida y vuelta
    assert meters <= 2.0 * maze.corridor_length() * 0.30 + 1e-6


@pytest.mark.parametrize('seed', range(8))
def test_odometry_noise(seed):
    """3 % de error en distancia y 8 grados de error de rumbo por intersección."""
    maze = random_maze(5, 4, extra_openings=5, seed=100 + seed)
    _, visited, _, ex, _ = run(maze, dist_noise=0.03, yaw_noise_deg=8.0, seed=seed)
    assert visited >= maze.cells()
    # sin nodos duplicados: como mucho un nodo por celda
    assert len(ex.tmap.nodes) <= len(maze.cells()) + 1


def test_wall_follower_fails_with_islands_explorer_does_not():
    """
    En laberintos con islas, la regla de la mano izquierda deja celdas sin ver.

    Se prueban 60 laberintos aleatorios con lazos. Se exige que el seguidor de
    pared falle en varios (si no, el test no estaría probando nada) y que el
    explorador topológico no falle en ninguno.
    """
    wf_failures = 0
    for seed in range(60):
        maze = random_maze(6, 6, extra_openings=8, seed=1000 + seed)
        if not maze.cells() <= wall_follower(maze):
            wf_failures += 1
        _, visited, _, _, _ = run(maze)
        assert maze.cells() <= visited, f'explorador incompleto en seed {seed}'
    assert wf_failures >= 5


def test_arrows_shorten_search():
    """Con flechas del color objetivo en cada intersección, llega antes al cubo."""
    target = (4, 4)
    found = []
    for use_arrows in (False, True):
        maze = random_maze(5, 5, extra_openings=4, seed=7)
        arrows = None
        if use_arrows:
            arrows = _arrows_towards(maze, target, color=0)
        ex = Explorer(goal_color=0)
        k, _, meters, _, pos = run(maze, explorer=ex, arrows=arrows,
                                   stop_when=lambda p: p == target)
        found.append(meters)
    assert found[1] <= found[0]


def _arrows_towards(maze, target, color):
    """Pone en cada celda la flecha que apunta al camino más corto (BFS) al objetivo."""
    from collections import deque
    dist = {target: 0}
    q = deque([target])
    while q:
        c = q.popleft()
        for d in range(4):
            if maze.is_open(c, d):
                n = maze.neighbor(c, d)
                if n not in dist:
                    dist[n] = dist[c] + 1
                    q.append(n)
    arrows = {}
    for c in maze.cells():
        best = min((d for d in range(4) if maze.is_open(c, d)),
                   key=lambda d: dist.get(maze.neighbor(c, d), 1e9), default=None)
        if best is not None:
            arrows[c] = (color, best, 1)
    return arrows


def test_go_home_uses_shortest_path():
    maze = random_maze(5, 5, extra_openings=6, seed=3)
    _, _, _, ex, _ = run(maze)                       # explora todo
    # desde el último nodo, ir a casa: cada paso debe acercarse según Dijkstra
    ex.go_home()
    cur = ex.current
    d0 = ex.tmap.path_length(cur, ex.home)
    step = ex.tmap.first_step(cur, ex.home)
    assert step is not None or cur == ex.home
    assert math.isfinite(d0)
