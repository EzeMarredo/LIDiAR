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


def test_anchor_after_a_turn_keeps_the_trail_to_start(node):
    # 3/12: dobló al oeste creyendo estar en (0,2) pero estaba en (0,1). El anclaje lo
    # puso en (-1,1) y el rastro empezaba de cero: ya no llegaba al inicio
    node._reset_map()
    for c in [(0, 1), (0, 2), (-1, 2)]:
        node.edges.add(edge(node.cell_xy, c))
        node.cell_xy = c
    node._visits[(-1, 2)] = 2
    node.visited |= {(0, 1), (0, 2), (-1, 2), (-1, 1)}
    # lo que sabía el mapa de los viajes anteriores
    node.walls |= {edge((-1, 2), (-2, 2)), edge((-1, 1), (-1, 2)), edge((-1, 1), (-1, 0))}
    node.edges |= {edge((-1, 2), (-1, 3)), edge((-1, 1), (0, 1)), edge((-1, 1), (-2, 1))}
    node.heading = 3
    # ve: adelante (oeste) libre, atrás (este) libre, norte y sur pared = (-1,1)
    node._anchor({0: False, 1: True, 2: False, 3: True})
    assert node.cell_xy == (-1, 1)
    assert node._trail == [START, (0, 1), (-1, 1)]          # sigue llegando al inicio


def test_new_cell_is_not_moved_to_a_parallel_corridor(node):
    # 4/12 (azul): bajó por el pasillo x=-3, dobló dos veces a la derecha y subió por el
    # pasillo x=-4. En (-4,2) (nueva) lo que veía coincidía con (-3,2): lo pasó al
    # pasillo de al lado y desde ahí el mapa quedó corrido
    node._reset_map()
    node.visited |= {(-3, 1), (-3, 2), (-3, 3), (-4, 0), (-4, 1), (-4, 2)}
    node.edges |= {edge((-3, 1), (-3, 2)), edge((-3, 2), (-3, 3)),
                   edge((-4, 1), (-4, 2))}
    node.walls |= {edge((-3, 2), (-4, 2)), edge((-3, 2), (-2, 2)),
                   edge((-4, 2), (-5, 2)), edge((-4, 2), (-4, 3))}
    node._trail = [START, (-4, 0), (-4, 1)]
    node.cell_xy, node.heading = (-4, 2), 0
    # pasillo norte-sur: adelante abierto contradice la pared que el mapa tenía en (-4,2)
    node._anchor({0: True, 1: False, 2: True, 3: False})
    assert node.cell_xy == (-4, 2) and node._anchors == 0


def test_trail_with_a_wall_is_dropped_and_not_followed_again(node):
    node._reset_map()
    for c in [(0, 1), (0, 2), (1, 2)]:
        node.edges.add(edge(node.cell_xy, c))
        node.cell_xy = c
    node.edges.discard(edge((0, 2), (1, 2)))     # había pared: se sacó del mapa
    assert node._trail_next() is None
    assert node._trail == []
