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


def test_flickering_side_does_not_anchor(node):
    # mismo caso que test_overshoot_into_known_dead_end_is_corrected, pero el
    # derecho va y viene (eco suelto): ese lado no cuenta y no alcanza para moverlo
    _known_map(node)
    node._visits[(0, 3)] = 2
    node.heading = 0
    node._us_hist.clear()
    for r in (OPEN, WALL, OPEN, WALL, OPEN):
        node._us_hist.append((OPEN, WALL, r))
    node._sense_cell()
    assert node.cell_xy == (0, 3) and node._anchors == 0


def test_next_trip_keeps_heading_from_imu(node):
    # 11/12: volvía al inicio mirando al canasto (rumbo 2) y el viaje 2 tomaba eso
    # como rumbo 0: el mapa quedaba espejado
    import math
    node._imu_ok = lambda: True
    node.yaw_target, node.heading = math.pi, 2
    node._yaw_now = lambda: math.pi + 0.2
    node.cell_xy, node.offset = (0, 1), 0.3
    node._on_cmd(msgs.NavCommand(mode=msgs.NavCommand.EXPLORE, target_color='green',
                                 reset_pose=True))
    assert node.cell_xy == START and node.offset == 0.0
    assert node.heading == 2 and node.yaw_target == pytest.approx(math.pi)
    # el operador lo dejó apuntando hacia adentro: rumbo 0
    node._yaw_now = lambda: 2.0 * math.pi - 0.1
    node._reset_pose(keep_heading=True)
    assert node.heading == 0 and node.yaw_target == pytest.approx(2.0 * math.pi)


def test_map_once_keeps_known_walls_on_a_later_pass(node):
    # 11/12: al volver a pasar, la celda un poco corrida hacía ver pasajes y paredes
    # que no existían y el mapa se rearmaba mal
    _known_map(node)
    node.anchor = False
    node.cell_xy, node.heading = (0, 2), 0
    node._visits[(0, 2)] = 1
    _see(node, OPEN, WALL, OPEN)                 # primera pasada: lo que ve el sensor
    assert sorted(node._sense_cell()) == [0, 1]
    node._visits[(0, 2)] = 2
    _see(node, WALL, OPEN, WALL)                 # segunda pasada: lecturas al revés
    assert sorted(node._sense_cell()) == [0, 1]  # manda el mapa
    assert edge((0, 2), (-1, 2)) in node.walls


def test_map_once_off_uses_sensors(node):
    _known_map(node)
    node.anchor, node.map_once = False, False
    node.cell_xy, node.heading = (0, 2), 0
    node._visits[(0, 2)] = 1
    _see(node, OPEN, WALL, OPEN)
    node._sense_cell()
    node._visits[(0, 2)] = 2
    _see(node, WALL, OPEN, WALL)
    assert node._sense_cell() == [-1]


def test_something_in_front_of_start_on_return_is_arrival(node):
    """Volviendo, el canasto en la entrada frena al robot en (0,1): llegó, no es pared."""
    node._reset_map()
    node.edges.add(edge(START, (0, 1)))
    node.visited.add((0, 1))
    node.cell_xy, node.heading, node.offset = (0, 1), 2, 0.05
    node.mode, node.goal = msgs.NavCommand.RETURN, START
    node._arrive(by_wall=True)
    assert edge(START, (0, 1)) in node.edges
    assert edge(START, (0, 1)) not in node.walls
    assert node.status == msgs.NavStatus.AT_START
    assert node.mode == msgs.NavCommand.HOLD


def test_wall_in_front_while_exploring_is_still_a_wall(node):
    node._reset_map()
    node.edges.add(edge((0, 1), (0, 2)))
    node.cell_xy, node.heading, node.offset = (0, 1), 0, 0.05
    node._arrive(by_wall=True)
    assert edge((0, 1), (0, 2)) in node.walls


def test_no_data_side_uses_the_map_and_keeps_it(node):
    # 12/12: al mover el brazo los ultrasonidos dieron SIN RESP; se tomaba como pared,
    # se anotaba y borraba el camino al inicio
    _known_map(node)
    node.anchor = False
    node.cell_xy, node.heading = (0, 2), 0
    _see(node, None, None, None)                 # los tres sin dato
    assert sorted(node._sense_cell()) == [0, 1]  # lo que el mapa sabe: recto y derecha
    assert edge((0, 2), (0, 3)) in node.edges    # el mapa no se tocó
    assert edge((0, 2), (0, 3)) not in node.walls
    assert edge((0, 2), (1, 2)) not in node.walls


def test_no_data_on_one_side_others_still_use_sensors(node):
    _known_map(node)
    node.anchor = False
    node.cell_xy, node.heading = (0, 2), 0
    _see(node, WALL, None, OPEN)                 # frontal ve pared, izquierdo sin dato
    assert node._sense_cell() == [1]
    assert edge((0, 2), (0, 3)) in node.walls    # el frontal sí se anota
    assert edge((0, 2), (-1, 2)) in node.walls   # el izquierdo queda como estaba (pared)
