"""Brazo manual: el acercamiento frena antes del cubo aunque el frontal pierda ecos."""

import pytest

rclpy = pytest.importorskip('rclpy')
msgs = pytest.importorskip('caid_interfaces.msg')

from caid_navigation.navigation_node import NavigationNode  # noqa: E402,I100

NavStatus = msgs.NavStatus


@pytest.fixture
def node():
    if not rclpy.ok():
        rclpy.init()
    n = NavigationNode()
    n.app_stop_early, n.app_stop_cam = 0.18, 0.30
    n.mode, n.target = msgs.NavCommand.APPROACH, 'blue'
    yield n
    n.destroy_node()


def test_lost_echoes_do_not_hide_the_cube(node):
    # ecos perdidos (3 m) entre lecturas reales: vale el mínimo
    for f in (3.0, 0.16, 3.0, 2.3, 3.0):
        node._us_hist.append((f, 0.3, 0.3))
    assert node._approach_stop_early(node._now()) is not None
    assert node.status == NavStatus.APPROACH_DONE


def test_far_readings_keep_going(node):
    for f in (3.0, 0.40, 2.3, 0.35, 3.0):
        node._us_hist.append((f, 0.3, 0.3))
    assert node._approach_stop_early(node._now()) is None


def test_camera_distance_minus_travel_stops(node):
    now = node._now()
    node.cubes['blue'] = (now, 0.60, 0.0)
    node.offset = 0.0
    assert node._approach_stop_early(now) is None       # lo vio a 0.60 m
    node.offset = 0.35                                  # avanzó 35 cm sin verlo de nuevo
    assert node._approach_stop_early(now + 0.1) is not None
