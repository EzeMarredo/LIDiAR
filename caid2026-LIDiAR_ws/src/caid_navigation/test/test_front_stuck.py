"""Frontal pegado: una lectura que no baja mientras las ruedas avanzan se ignora."""

import pytest

rclpy = pytest.importorskip('rclpy')

from caid_navigation.navigation_node import FRONT_FREE, NavigationNode, Phase  # noqa: E402,I100


@pytest.fixture
def node():
    if not rclpy.ok():
        rclpy.init()
    n = NavigationNode()
    n.phase, n._v_cmd, n.enc_scale = Phase.MOVE, 0.15, 1.0
    n.front_stuck_dist = 0.15                # los casos de abajo avanzan de a 5 cm
    n._enc_ok = lambda: True
    yield n
    n.destroy_node()


def _feed(node, pairs):
    out = []
    for d, f in pairs:
        node._enc = (d, 0.0, 0.0, 0.0, 14.0)
        out.append(node._front_unstuck(f))
    return out


def test_stuck_reading_is_ignored(node):
    # 3/12: 0.33 fijo mientras avanzaba hacia el cubo a 1 m
    out = _feed(node, [(0.00, 0.33), (0.05, 0.34), (0.10, 0.33), (0.16, 0.34), (0.20, 0.33)])
    assert out[:3] == [0.33, 0.34, 0.33]
    assert out[3] == FRONT_FREE and out[4] == FRONT_FREE      # libre, no "sin dato" (= pared)
    assert 'pegado' in node.detail


def test_real_wall_getting_closer_is_kept(node):
    out = _feed(node, [(0.00, 0.60), (0.05, 0.55), (0.10, 0.50), (0.20, 0.40), (0.30, 0.30)])
    assert out == [0.60, 0.55, 0.50, 0.40, 0.30]


def test_stuck_cleared_when_reading_changes_or_turning(node):
    _feed(node, [(0.00, 0.33), (0.20, 0.33)])
    assert node._front_stuck_val is not None
    assert _feed(node, [(0.25, 0.20)]) == [0.20]           # cambió: vuelve a valer
    _feed(node, [(0.30, 0.33), (0.50, 0.33)])
    node._begin_turn(1)
    node.phase = Phase.SETTLE
    assert node._front_unstuck(0.33) == 0.33                # girado: pared real posible


def test_stopped_robot_never_flags(node):
    node._v_cmd = 0.0
    assert _feed(node, [(0.0, 0.33), (0.5, 0.33)]) == [0.33, 0.33]


def test_stuck_front_opens_the_way_instead_of_a_wall(node):
    # antes devolvía None ("sin respuesta") y _sense_cell lo anotaba como pared
    for d, f in [(0.00, 0.33), (0.05, 0.34), (0.10, 0.33)]:
        node._enc = (d, 0.0, 0.0, 0.0, 14.0)
        node._us_hist.append((node._front_unstuck(f), 0.25, 0.25))
    node._enc = (0.16, 0.0, 0.0, 0.0, 14.0)
    node._us_hist.append((node._front_unstuck(0.34), 0.25, 0.25))
    node.cell_xy, node.heading = (0, 2), 0
    assert node._us_median(0) == FRONT_FREE           # el historial también se limpió
    assert 0 in node._sense_cell()                    # adelante abierto, no pared


def test_all_three_frozen_pauses_instead_of_ignoring(node):
    # 10/12: frontal 60, izq 56, der 59 sin moverse en un pasillo (sin alimentación):
    # antes ignoraba el frontal y siguió hasta chocar la pared
    node.left, node.right = 0.558, 0.592
    out = _feed(node, [(0.00, 0.602), (0.05, 0.602), (0.10, 0.601), (0.16, 0.602)])
    assert out[-1] == 0.602                         # no lo pasa a "libre"
    assert node._us_frozen is not None and node._front_stuck_val is None
    node._us_t = node._now()
    assert node._link_pause(0.05) and 'congelados' in node.detail
    from std_msgs.msg import Float32MultiArray
    node._on_us(Float32MultiArray(data=[0.30, 0.11, 0.12]))   # vuelven a medir
    assert node._us_frozen is None
    node._us_t = node._now()
    assert not node._link_pause(0.05)


def test_front_stuck_alone_in_corridor_keeps_old_behavior(node):
    # pasillo: laterales fijos y cerca (10-12 cm), el frontal pegado lejos -> se ignora
    node.left, node.right = 0.10, 0.12
    out = _feed(node, [(0.00, 0.33), (0.05, 0.34), (0.10, 0.33), (0.16, 0.34)])
    assert out[-1] == FRONT_FREE and node._us_frozen is None
