"""Anclaje: lo que ven los sensores en una celda conocida corrige la celda estimada."""

import pytest

rclpy = pytest.importorskip('rclpy')
msgs = pytest.importorskip('caid_interfaces.msg')

from caid_navigation.navigation_node import edge, NavigationNode, START  # noqa: E402,I100

OPEN, WALL = 2.0, 0.10


@pytest.fixture
def node():
    if not rclpy.ok():
        rclpy.init()
    n = NavigationNode()
    n.mode = msgs.NavCommand.EXPLORE
    n._us_t = n._now()
    yield n
    n.destroy_node()


def _known_map(node):
    """Pasillo (0,1)-(0,2)-(0,3), callejón en (0,3); en (0,2) sale un pasillo al este."""
    node._reset_map()
    for c in [(0, 1), (0, 2), (0, 3)]:
        node.edges.add(edge(node.cell_xy, c))
        node.cell_xy = c
    node.visited |= {(0, 1), (0, 2), (0, 3)}
    node.edges.add(edge((0, 2), (1, 2)))
    node.walls |= {edge((0, 2), (-1, 2)),
                   edge((0, 3), (0, 4)), edge((0, 3), (1, 3)), edge((0, 3), (-1, 3))}


def _see(node, front, left, right):
    node._us_hist.clear()
    for _ in range(5):
        node._us_hist.append((front, left, right))


def test_overshoot_into_known_dead_end_is_corrected(node):
    _known_map(node)
    node._visits[(0, 3)] = 2                  # segunda vez que pasa por (0,3)
    # creía estar en (0,3) (callejón) mirando al norte, pero ve: adelante libre,
    # derecha (este) libre, izquierda pared = lo que el mapa sabe de (0,2)
    node.heading = 0
    _see(node, OPEN, WALL, OPEN)
    node._sense_cell()
    assert node.cell_xy == (0, 2)
    assert node._anchors == 1 and 'anclaje' in node.detail
    assert node._trail[-1] == (0, 2)


def test_overshoot_past_dead_end_into_new_cell(node):
    _known_map(node)
    # en el callejón (0,3) los encoders contaron una celda de más: "llegó" a (0,4)
    node.edges.add(edge((0, 3), (0, 4)))      # lo que agrega _arrive
    node.cell_xy = (0, 4)
    node.visited.add((0, 4))
    node.heading = 0
    _see(node, WALL, WALL, WALL)              # ve el callejón: igual que (0,3)
    node._sense_cell()
    assert node.cell_xy == (0, 3)
    assert (0, 4) not in node.visited                       # la celda falsa se borra
    assert edge((0, 3), (0, 4)) not in node.edges


def test_single_noisy_side_does_not_move_it(node):
    _known_map(node)
    node.cell_xy, node.heading = (0, 2), 0
    node._visits[(0, 2)] = 2
    _see(node, OPEN, OPEN, OPEN)              # izquierda "libre" por un eco: 1 contradicción
    node._sense_cell()
    assert node.cell_xy == (0, 2) and node._anchors == 0


def test_tie_between_two_cells_does_not_move_it(node):
    # (1,1) y (1,3) son iguales (pasillos este-oeste): cualquiera podría ser, no se toca
    node._reset_map()
    node.visited |= {(1, 1), (1, 2), (1, 3)}
    for c in [(1, 1), (1, 3)]:
        node.edges |= {edge(c, (0, c[1])), edge(c, (2, c[1]))}
        node.walls |= {edge(c, (1, c[1] + 1)), edge(c, (1, c[1] - 1))}
    node.walls |= {edge((1, 2), (0, 2)), edge((1, 2), (2, 2))}
    node.cell_xy, node.heading = (1, 2), 1
    node._visits[(1, 2)] = 2
    _see(node, OPEN, WALL, WALL)              # pasillo este-oeste: contradice a (1,2)
    node._sense_cell()
    assert node.cell_xy == (1, 2) and node._anchors == 0
