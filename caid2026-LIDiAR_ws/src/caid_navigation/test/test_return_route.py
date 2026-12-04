"""Volver al inicio con el mapa cortado y encoders muertos."""

import pytest

rclpy = pytest.importorskip('rclpy')
msgs = pytest.importorskip('caid_interfaces.msg')

from caid_navigation.navigation_node import (  # noqa: E402,I100
    edge, FIRST_CELL, NavigationNode, START)
from std_msgs.msg import Int32MultiArray        # noqa: E402

NavStatus = msgs.NavStatus


@pytest.fixture
def node():
    if not rclpy.ok():
        rclpy.init()
    n = NavigationNode()
    yield n
    n.destroy_node()


def test_return_with_cut_map_uses_visited_cells(node):
    # recorrió (0,1)..(0,4) pero un "trabado" falso borró el paso (0,2)-(0,3)
    node.visited = {START, (0, 1), (0, 2), (0, 3), (0, 4)}
    node.edges = {edge(START, FIRST_CELL), edge((0, 1), (0, 2)), edge((0, 3), (0, 4))}
    node.blocked = {edge((0, 2), (0, 3))}
    node.cell_xy, node.goal = (0, 4), START
    assert node._bfs((0, 4), lambda c: c == START) is None
    route = node._bfs((0, 4), lambda c: c == START, node._hopeful_neighbors)
    assert route == [(0, 4), (0, 3), (0, 2), (0, 1), START]


def test_return_does_not_cross_walls_seen(node):
    node.visited = {START, (0, 1), (0, 2), (1, 2)}
    node.edges = {edge(START, FIRST_CELL), edge((0, 1), (0, 2))}
    node.walls = {edge((0, 2), (1, 2))}
    node.cell_xy, node.goal = (1, 2), START
    assert node._bfs((1, 2), lambda c: c == START, node._hopeful_neighbors) is None
    node.mode = msgs.NavCommand.RETURN
    node.return_wall_follow = False             # sin el respaldo: no hay camino
    assert node._decide_goto() is None
    assert node.status == NavStatus.NO_ROUTE


def test_lost_return_follows_the_wall_until_outside(node):
    # sin camino en el mapa: en vez de NO_ROUTE sigue la pared derecha
    node.visited = {START, (0, 1), (0, 2), (1, 2)}
    node.edges = {edge(START, FIRST_CELL), edge((0, 1), (0, 2))}
    node.walls = {edge((0, 2), (1, 2))}
    node.cell_xy, node.goal, node.heading = (1, 2), START, 0
    node.mode = msgs.NavCommand.RETURN
    node._last_opened = [0, 1, -1]              # cruce: derecha abierta
    assert node._decide_goto() == 1             # mano derecha
    assert node._lost_return and node.status == NavStatus.RETURNING
    node.cell_xy = (2, 2)
    node._last_opened = [-1]                    # solo la izquierda
    assert node._decide_goto() == -1
    node.cell_xy = (2, 3)
    node._last_opened = []                      # callejón
    assert node._decide_goto() == 2
    # sale del laberinto: los dos laterales abiertos -> zona de inicio
    node.front, node._us_t = 2.0, node._now()
    for _ in range(5):
        node._us_hist.append((2.0, 2.0, 2.0))
    assert node._looks_outside()
    node._decide()
    assert node.status == NavStatus.AT_START and node.cell_xy == START
    assert not node._lost_return


def test_dead_encoders_are_ignored(node):
    for _ in range(5):
        node._on_ticks(Int32MultiArray(data=[0, 0, 0, 0]))
    assert not node._ticks_alive
    node._on_ticks(Int32MultiArray(data=[3, 3, 3, 3]))
    assert node._ticks_alive


def test_dead_end_escape_turns_at_side_opening(node):
    from caid_navigation.navigation_node import Phase
    node.reactive, node.heading, node.cell_xy, node.offset = True, 2, (0, 2), 0.0
    node._execute(2, [])                      # callejón: media vuelta
    assert node._seek_side
    node._start(Phase.MOVE)
    node.offset = 0.30
    for _ in range(3):
        node._us_hist.append((0.9, 0.12, 0.15))  # costados cerrados
    assert node._seek_step() is None
    for _ in range(3):
        node._us_hist.append((0.9, 0.12, 1.20))  # se abre la derecha
    assert node._seek_step() is None          # recién la ve: sigue hasta centrarse
    node.offset += node.seek_lead + 0.01
    assert node._seek_step() is not None
    assert node.phase == Phase.TURN and node._turn_rel == 1
    assert not node._seek_side


def test_vision_looks_at_side_corridors_then_follows_arrow(node):
    node.reactive, node.vision = True, True
    node.look_sides = True                      # mirar los costados (decision.look_sides)
    node.mode, node.target = msgs.NavCommand.EXPLORE, 'red'
    node.cell_xy, node.heading = (0, 3), 0
    node._last_opened = [1, -1]                 # T: pared adelante
    assert node._decide_vision() == 1           # gira a mirar la derecha
    assert node._look_after_turn
    node.heading, node._look_after_turn = 1, False
    node._last_opened = [0, 1]
    # mirando a la derecha ve una flecha roja adelante, en el pasillo
    node.react_arrows['red'] = (node._now(), 1, 0.0)
    assert node._decide_vision() == 0
    assert 'flecha red' in node.detail


def test_trail_prunes_dead_ends_and_loops(node):
    node._reset_map()
    for c in [(0, 1), (0, 2), (1, 2), (0, 2), (0, 3), (1, 3), (1, 4), (0, 4), (0, 3), (0, 4)]:
        node.cell_xy = c
    # el callejón (1,2) y la vuelta (1,3)-(1,4)-(0,4) quedan afuera
    assert node._trail == [START, (0, 1), (0, 2), (0, 3), (0, 4)]
    node.cell_xy = (5, 5)                       # salto (re-anclaje): empieza de nuevo
    assert node._trail == [(5, 5)]


def _walk(node, cells):
    node._reset_map()
    for c in cells:
        node.edges.add(edge(node.cell_xy, c))
        node.cell_xy = c


def test_return_retraces_the_trail_before_the_map(node):
    _walk(node, [(0, 1), (1, 1), (2, 1), (2, 2), (1, 2)])
    # una lectura falsa abrió un atajo (1,2)-(0,2)-(0,1): el BFS lo tomaría
    node.edges |= {edge((1, 2), (0, 2)), edge((0, 2), (0, 1))}
    assert node._bfs((1, 2), lambda c: c == START)[1] == (0, 2)
    node.mode, node.goal, node.heading = msgs.NavCommand.RETURN, START, 3   # llegó hacia el oeste
    assert node._decide_goto() == 2             # media vuelta: hacia (2,2), por donde vino
    assert 'por donde vine' in node.detail
    node.heading, node.cell_xy = 1, (2, 2)
    assert node._trail[-1] == (2, 2)
    assert node._decide_goto() == 1             # rumbo este, (2,1) al sur: derecha


def test_trail_with_a_wall_falls_back_to_the_map(node):
    _walk(node, [(0, 1), (1, 1), (2, 1), (2, 2), (1, 2)])
    node.edges |= {edge((1, 2), (0, 2)), edge((0, 2), (0, 1))}
    node.edges.discard(edge((2, 2), (1, 2)))
    node.walls.add(edge((2, 2), (1, 2)))        # al volver había pared
    node.mode, node.goal, node.heading = msgs.NavCommand.RETURN, START, 3
    assert node._decide_goto() == 0             # rumbo oeste: (0,2) adelante, por el mapa
    assert 'por donde vine' not in node.detail


def test_broken_trail_is_not_followed(node):
    # 3/12: el rastro cortado (empezaba en (-1,1), no en el inicio) lo hacía ir y venir
    # entre (0,1) y (-1,1) con la entrada al lado
    node._reset_map()
    node.edges |= {edge((0, 1), (-1, 1))}
    node._trail = [(-1, 1), (0, 1)]
    node._cell_xy, node.heading = (0, 1), 1
    node.mode, node.goal = msgs.NavCommand.RETURN, START
    assert node._trail_next() is None
    assert node._decide_goto() == 1               # rumbo este: el inicio (sur) a la derecha
    assert 'por donde vine' not in node.detail
