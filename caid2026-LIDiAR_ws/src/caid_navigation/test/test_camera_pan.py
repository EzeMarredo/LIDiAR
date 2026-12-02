"""Mirar los pasillos de un cruce girando la cámara (servo) en vez del robot."""

import pytest

rclpy = pytest.importorskip('rclpy')
msgs = pytest.importorskip('caid_interfaces.msg')

from caid_navigation.navigation_node import NavigationNode, WAIT  # noqa: E402,I100
from std_msgs.msg import Float32                                   # noqa: E402

ArrowDetection, ArrowDetectionArray = msgs.ArrowDetection, msgs.ArrowDetectionArray
NavCommand = msgs.NavCommand


class _Cap:
    def __init__(self):
        self.msgs = []

    def publish(self, m):
        self.msgs.append(m)


@pytest.fixture
def node():
    if not rclpy.ok():
        rclpy.init()
    n = NavigationNode()
    clock = [100.0]
    n._now = lambda: clock[0]
    n._clock = clock
    n.pan_pub = _Cap()
    n.reactive = n.vision = True
    n.look_sides = True              # estos tests prueban el procedimiento de mirar
    n.mode, n.target = NavCommand.EXPLORE, 'red'
    n.cell_xy, n.heading = (0, 3), 0
    yield n
    n.destroy_node()


def _pan(node, deg, dt=0.05):
    node._clock[0] += dt
    node._on_pan_state(Float32(data=float(deg)))


def _arrow(node, direction, stamp):
    a = ArrowDetection(direction=direction, color='red', confidence=0.9)
    m = ArrowDetectionArray(arrows=[a])
    m.header.stamp.sec, m.header.stamp.nanosec = int(stamp), int((stamp % 1) * 1e9)
    node._on_arrows(m)


def test_looks_with_camera_and_follows_arrow_in_side_corridor(node):
    _pan(node, 0.0)
    node._last_opened = [1, -1]                  # T: pared adelante
    assert node._decide_vision() == WAIT         # no gira el robot
    assert node.heading == 0
    assert node.pan_pub.msgs[-1].data < -80.0    # cámara a la derecha
    for d in range(0, -90, -15):                 # la cámara gira
        _pan(node, d)
    _pan(node, -85.0)
    assert node._pan_look_step()                 # todavía asentándose
    node._clock[0] += 0.5
    _pan(node, -85.0)
    # flecha roja "adelante" vista mirando a la derecha: rumbo absoluto = derecha (1)
    _arrow(node, ArrowDetection.FORWARD, node._now())
    assert node.react_arrows['red'][1] == 1
    assert node._look['found'] == (1, 'red')
    node._last_opened = [1, -1]
    assert node._decide_vision() == 1            # dobla a la derecha, hacia la flecha
    assert 'pasillo' in node.detail


def test_arrow_seen_while_camera_moves_is_ignored(node):
    _pan(node, 0.0)
    _pan(node, 30.0)                             # moviéndose
    _arrow(node, ArrowDetection.LEFT, node._now())
    assert 'red' not in node.react_arrows


def test_side_view_maps_arrow_direction(node):
    _pan(node, 85.0)
    node._clock[0] += 1.0
    _pan(node, 85.0)
    # mirando a la izquierda (oeste), una flecha a la izquierda en la imagen = sur
    _arrow(node, ArrowDetection.LEFT, node._now())
    assert node.react_arrows['red'][1] == 2


def test_without_camera_servo_turns_the_robot_as_before(node):
    node._last_opened = [1, -1]
    assert node._decide_vision() == 1            # gira el robot a mirar
    assert not node.pan_pub.msgs


def test_camera_that_does_not_move_falls_back_to_turning(node):
    _pan(node, 0.0)
    node._last_opened = [1, -1]
    assert node._decide_vision() == WAIT
    for _ in range(int(node.pan_timeout / 0.05) + 2):
        _pan(node, 0.0)                          # el servo no se mueve
        node._pan_look_step()
    assert node._pan_failed
    node._last_opened = [1, -1]
    assert node._decide_vision() == 1


def test_camera_that_cannot_reach_a_side_turns_the_robot_for_it(node):
    _pan(node, 0.0)
    node._last_opened = [1, -1]
    assert node._decide_vision() == WAIT         # cámara a la derecha (-85)
    for d in range(0, -55, -10):                 # el servo llega solo a -50
        _pan(node, d)
    for _ in range(12):
        _pan(node, -50.0)
        node._pan_look_step()
    node._last_opened = [1, -1]
    assert node._decide_vision() == 1            # ese costado: gira el robot


def test_arrow_seen_before_turning_is_followed_by_its_direction(node):
    # Mirando al norte ve una flecha roja "derecha" en la pared de enfrente (rumbo este).
    node.react_arrows['red'] = (node._now(), 1, 0.0, 0)
    # Gira a la izquierda (oeste) para mirar ese pasillo; adelante está abierto.
    node.heading = 3
    node._last_opened = [0, 1]
    # Antes: "sigo hasta la pared de la flecha" -> seguía al oeste (al revés).
    rel = node._vision_seen([0, 1])
    assert rel == 2                               # media vuelta: hacia el este
    assert 'antes de girar' in node.detail


def test_arrow_ahead_same_view_still_goes_to_its_wall(node):
    node.react_arrows['red'] = (node._now(), 1, 0.05, 0)
    assert node._vision_seen([0, 1]) == 0         # sigue hasta la pared de la flecha


def test_right_arrow_followed_even_if_side_reads_borderline(node):
    # pista (mapa_1838): pared adelante, derecha a 0.57 m con el umbral viejo de 0.60
    node.side_wall = 0.60
    for _ in range(5):
        node._us_hist.append((0.16, 0.88, 0.57))
    node.react_arrows['green'] = (node._now(), 1, 0.0, 0)     # flecha: a la derecha
    node.target = 'green'
    assert node._vision_seen([-1]) == 1                      # dobla a la derecha
    assert 'flecha green' in node.detail


def test_after_looking_left_without_arrows_prefers_straight(node):
    # T sin pared adelante (adelante e izquierda abiertos). Sin servo: mira la izquierda
    # girando el robot; sin flechas, antes elegía la izquierda (la que tenía enfrente).
    node._last_opened = [0, -1]
    assert node._decide_vision() == -1           # gira a mirar la izquierda
    node.heading, node._look_after_turn = 3, False
    node._last_opened = [1, 0]                   # mirando al oeste: derecha = norte
    rel = node._decide_vision()
    assert (node.heading + rel) % 4 == 0         # vuelve al norte: sigue derecho


def test_no_arrows_right_hand_rule_avoiding_used_exits(node):
    node.pan_look = False                        # sin mirar: directo a la decisión
    node._look = {'cell': node.cell_xy, 'start': 0, 'back': 2, 'opts': [0, 1, 3],
                  'todo': []}
    assert node._decide_vision() == 1            # cruce de 4: mano derecha
    assert 'mano derecha' in node.detail
    node.taken[(node.cell_xy, 1)] = 1            # ya salió por la derecha
    node._look = {'cell': node.cell_xy, 'start': 0, 'back': 2, 'opts': [0, 1, 3],
                  'todo': []}
    assert node._decide_vision() == 0            # ahora derecho (después la izquierda)


def test_arrow_has_priority_over_right_hand(node):
    node.react_arrows['red'] = (node._now(), 3, 0.0, 0)   # flecha: a la izquierda
    for _ in range(5):
        node._us_hist.append((0.16, 0.9, 0.9))
    assert node._vision_seen([1, -1]) == -1


def _arrow_at(node, direction, x, y, color='red'):
    a = ArrowDetection(direction=direction, color=color, confidence=0.9)
    a.position_valid = True
    a.position.x, a.position.y = x, y
    m = ArrowDetectionArray(arrows=[a])
    m.header.stamp.sec = int(node._now())
    node._on_arrows(m)


def test_arrow_far_ahead_is_not_used_at_the_first_junction(node):
    # ve la flecha "derecha" en una pared 1.2 m adelante; acá se abre la derecha
    node.cell, node.offset = 0.6, 0.0
    _arrow_at(node, ArrowDetection.RIGHT, 1.2, 0.05)
    assert node._vision_seen([0, 1]) == 0                 # sigue derecho hasta esa pared
    assert 'adelante' in node.detail
    # una celda más adelante, con la pared de la flecha enfrente: dobla a la derecha
    node.cell_xy = (0, 4)
    assert node._vision_seen([1, -1]) == 1


def test_arrow_on_this_junction_wall_turns_now(node):
    node.cell, node.offset = 0.6, 0.0
    _arrow_at(node, ArrowDetection.RIGHT, 0.35, 0.0)
    assert node._vision_seen([0, 1]) == 1                 # es de este cruce
    assert 'red' not in node.react_arrows


def test_arrow_behind_is_dropped(node):
    node.cell, node.offset = 0.6, 0.0
    _arrow_at(node, ArrowDetection.RIGHT, 0.3, 0.0)
    node.cell_xy = (0, 5)                                 # pasó ese cruce
    assert node._vision_seen([0, 1]) is None
    assert 'red' not in node.react_arrows


def test_follows_other_pending_color_without_target_arrows(node):
    node.cell, node.offset = 0.6, 0.0
    _arrow_at(node, ArrowDetection.LEFT, 0.35, 0.0, color='green')
    assert node._vision_seen([-1, 1]) == -1
    assert 'no veo flechas red' in node.detail


def test_does_not_follow_a_color_already_delivered(node):
    node.cell, node.offset = 0.6, 0.0
    node.colors_left = ['red', 'blue']
    _arrow_at(node, ArrowDetection.LEFT, 0.35, 0.0, color='green')
    assert node._vision_seen([-1, 1]) is None


def test_turning_after_an_arrow_forgets_the_other_arrows_of_this_junction(node):
    # pista 2/12: siguió la roja a la derecha y en el cruce siguiente pegó media
    # vuelta por la azul que había visto en la misma pared
    node.cell, node.offset = 0.6, 0.0
    _arrow_at(node, ArrowDetection.RIGHT, 0.35, 0.0)
    _arrow_at(node, ArrowDetection.LEFT, 0.35, 0.0, color='blue')
    assert node._vision_seen([1, -1]) == 1
    node._begin_turn(1)
    assert not node.react_arrows


def test_without_arrows_simple_right_hand(node):
    node.look_sides = False
    _pan(node, 0.0)
    node._last_opened = [0, 1, -1]
    assert node._decide_vision() == 1             # derecha, sin girar a mirar
    assert not node.pan_pub.msgs or node.pan_pub.msgs[-1].data == 0.0
    node._last_opened = [0, -1]
    assert node._decide_vision() == 0             # recto
    node._last_opened = [-1]
    assert node._decide_vision() == -1
    node._last_opened = []
    assert node._decide_vision() == 2


def test_weak_arrow_far_ahead_wins_over_right_hand(node):
    # pista 2/12: flecha roja "derecha" a 1.27 m, confianza 0.4; se abría la derecha
    node.look_sides = False
    node.cell, node.offset = 0.6, 0.0
    node.arrow_min_conf = 0.35
    a = ArrowDetection(direction=ArrowDetection.RIGHT, color='red', confidence=0.4)
    a.position_valid = True
    a.position.x, a.position.y = 1.27, -0.10
    m = ArrowDetectionArray(arrows=[a])
    m.header.stamp.sec = int(node._now())
    node._on_arrows(m)
    node._last_opened = [0, 1, -1]
    assert node._decide_vision() == 0             # sigue hasta la pared de la flecha


def test_far_front_wall_is_approached_before_deciding(node):
    # pista 2/12: frenó 17 cm antes del cruce (frontal 0.37 con front_stop 0.20): los
    # laterales veían pared, daba "sin salida" con la flecha a la derecha a la vista
    from caid_navigation.navigation_node import Phase
    from std_msgs.msg import Float32MultiArray
    node.look_sides = False
    node.front_stop, node.front_wall = 0.20, 0.45
    for _ in range(5):
        node._on_us(Float32MultiArray(data=[0.37, 0.28, 0.28]))
    node._start(Phase.SETTLE)
    node._decide()
    assert node.phase == Phase.MOVE and 'me acerco' in node.detail
    # ya frente a la pared, decide (una sola vez por celda y rumbo)
    for _ in range(5):
        node._on_us(Float32MultiArray(data=[0.20, 0.28, 0.80]))
    node._start(Phase.SETTLE)
    node._decide()
    assert node.phase == Phase.TURN and node._turn_rel == 1


def test_two_arrows_same_color_keeps_the_nearest(node):
    # pista 2/12: verde "izquierda" a 0.6 m y verde "derecha" a 1.6 m en la misma imagen
    node.cell, node.offset, node.target = 0.6, 0.0, 'green'
    near = ArrowDetection(direction=ArrowDetection.LEFT, color='green', confidence=0.8)
    far = ArrowDetection(direction=ArrowDetection.RIGHT, color='green', confidence=0.6)
    for a, (x, y) in ((near, (0.40, 0.1)), (far, (1.4, -0.15))):
        a.position_valid = True
        a.position.x, a.position.y = x, y
    m = ArrowDetectionArray(arrows=[near, far])
    m.header.stamp.sec = int(node._now())
    node._on_arrows(m)
    assert node._vision_seen([-1]) == -1


def test_target_arrow_that_does_not_fit_tries_other_colors(node):
    # buscando la roja: la roja guardada no aplica, pero hay una verde de este cruce
    node.cell, node.offset = 0.6, 0.0
    _arrow_at(node, ArrowDetection.LEFT, 0.35, 0.0, color='red')       # izquierda: cerrada
    _arrow_at(node, ArrowDetection.RIGHT, 0.35, 0.0, color='green')
    assert node._vision_seen([1]) == 1
    assert 'green' in node.detail
