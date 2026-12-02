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
    assert node._decide_goto() is None
    assert node.status == NavStatus.NO_ROUTE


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
