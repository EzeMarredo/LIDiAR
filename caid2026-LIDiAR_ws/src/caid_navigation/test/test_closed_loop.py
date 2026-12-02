"""
navigation_node en lazo cerrado contra la física simulada (maze_physics).

A diferencia de fake_maze (que "teletransporta" al robot de celda en celda),
acá el robot se mueve de verdad: los motores no hacen exactamente lo pedido, el
skid-steer gira menos de lo que se le pide, un lado empuja más que el otro, el
IMU tiene sesgo residual y los ultrasónicos tienen cono, ruido y retardo.
Se verifica que explore todo el laberinto sin chocar, que el mapa armado sea el
real y que vuelva al inicio.

Correr (con el workspace compilado y sourceado):
  cd caid2026-LIDiAR_ws/src/caid_navigation && python3 -m pytest test/test_closed_loop.py -v
Comparación con / sin IMU:
  python3 test/test_closed_loop.py
"""

import math

import pytest

rclpy = pytest.importorskip('rclpy')
msgs = pytest.importorskip('caid_interfaces.msg')

from caid_navigation.esp_motion import EspMotion  # noqa: E402,I100
from caid_navigation.maze_physics import (  # noqa: E402
    DEFAULT_MAZE, imu_msg, Maze, MAZE_8X8, Robot)
from caid_navigation.navigation_node import NavigationNode, Phase  # noqa: E402
from std_msgs.msg import Float32MultiArray                       # noqa: E402

NavCommand, NavStatus = msgs.NavCommand, msgs.NavStatus

# mismos valores que navigation_node en caid_params.yaml (el nodo del test se
# crea sin el yaml, con los valores por defecto del código). front_stop es lo que
# lee el frontal con el robot centrado frente a una pared (paso 4 de la
# calibración): en el robot simulado, medio pasillo (19 cm) menos lo que el
# sensor está adelantado del centro (10 cm). Con 0.07 cada corrección con la
# pared de enfrente dejaba el robot 2 cm pasado del centro de la celda.
CONFIG = {'cell': 0.40, 'side_wall': 0.25, 'front_wall': 0.30, 'front_stop': 0.09,
          'side_target': 0.09}
# pasillos largos y rectos: prueba la odometría sin encoders y el pasar de largo
LONG_CORRIDORS = [
    ((0, 0), (0, 1)), ((0, 1), (0, 2)), ((0, 2), (0, 3)), ((0, 3), (0, 4)), ((0, 4), (0, 5)),
    ((0, 5), (1, 5)), ((1, 5), (2, 5)), ((2, 5), (3, 5)),
    ((3, 5), (3, 4)), ((3, 4), (3, 3)), ((3, 3), (3, 2)), ((3, 2), (3, 1)),
    ((0, 2), (1, 2)), ((1, 2), (2, 2)),
]


class _Capture:
    def __init__(self):
        self.last = None
        self.new = None

    def publish(self, msg):
        self.last = self.new = msg

    def take(self):
        m, self.new = self.new, None
        return m

    def get_subscription_count(self):
        return 0


def run_closed_loop(passages, seed=0, imu=True, overrides=None, t_max=400.0, robot_kw=None,
                    esp=False):
    """
    Explora y vuelve. Devuelve un dict con el resultado (no hace asserts).

    esp=True: el firmware nuevo, con el control de movimiento en la ESP (esp_motion =
    motion.c): la navegación manda /motion/cmd y la ESP cierra los lazos.
    """
    if not rclpy.ok():
        rclpy.init()
    maze = Maze(passages, cell=CONFIG['cell'])
    robot = Robot(maze, seed=seed, imu=imu, **(robot_kw or {}))
    node = NavigationNode()
    clock = [0.0]
    node._now = lambda: clock[0]
    node._phase_t0 = node._last_loop_t = 0.0
    node.cmd_pub = _Capture()
    node.motion_pub = _Capture()
    node.status_pub = _Capture()
    node.tf_pub = None
    for k, v in {**CONFIG, **(overrides or {})}.items():
        setattr(node, k, v)
    fw = None
    if esp:
        node.on_esp = True
        fw = EspMotion()

    def spin(until, t_limit):
        next_loop = clock[0]
        while clock[0] < t_limit:
            if fw is not None:
                robot.run_esp(fw)
            robot.step(0.005)
            clock[0] = robot.t
            us, im = robot.poll()
            if us is not None:
                node._on_us(Float32MultiArray(data=us))
            if im is not None:
                node._on_imu(imu_msg(*im))
                if fw is not None:
                    node._on_motion_state(Float32MultiArray(data=fw.state))
            if clock[0] >= next_loop:
                next_loop += 1.0 / node.rate
                node._loop()
                if fw is None:
                    tw = node.cmd_pub.last
                    robot.cmd = (tw.linear.x, tw.angular.z) if tw is not None else (0.0, 0.0)
                else:
                    m, tw = node.motion_pub.take(), node.cmd_pub.take()
                    if m is not None:
                        fw.command(list(m.data), robot.t)
                    if tw is not None:
                        fw.set_twist(tw.linear.x, tw.angular.z, robot.t)
            if robot.collided:
                return 'choque'
            if until():
                return 'ok'
        return 'timeout'

    spin(lambda: False, 1.5)                    # IMU y ultrasónicos llegando, quieto
    node._on_cmd(NavCommand(mode=NavCommand.EXPLORE, target_color='red', reset_map=True))
    end1 = spin(lambda: node.phase == Phase.HOLD and node.status == NavStatus.EXPLORED_ALL,
                clock[0] + t_max)
    t_explore = clock[0]
    explored = set(node.visited)
    edges = set(node.edges)
    node._on_cmd(NavCommand(mode=NavCommand.RETURN))
    end2 = spin(lambda: node.phase == Phase.HOLD and node.status == NavStatus.AT_START,
                clock[0] + t_max) if end1 == 'ok' else 'no corrió'

    true_edges = {tuple(sorted(tuple(c) for c in p)) for p in maze.open}
    node_edges = {tuple(sorted(e)) for e in edges}
    result = {
        'explore': end1, 'back': end2, 't_explore': t_explore, 't_total': clock[0],
        'missing': maze.cells - explored, 'wrong_edges': node_edges - true_edges,
        'robot_cell': robot.cell(), 'node_cell': node.cell_xy,
        'yaw_err': math.degrees(_heading_err(robot, node)),
        'speed_scale': node.speed_scale, 'esp_used': node._esp_was_alive,
        'enc_used': node._enc_alive and not node._enc_bad}
    node.destroy_node()
    return result


def _heading_err(robot, node):
    expected = math.pi / 2.0 - node.heading * math.pi / 2.0
    return math.atan2(math.sin(robot.yaw - expected), math.cos(robot.yaw - expected))


def _check(r):
    assert r['explore'] == 'ok', r
    assert not r['missing'], r
    assert not r['wrong_edges'], r
    assert r['back'] == 'ok', r
    assert r['robot_cell'] == (0, 0), r
    assert abs(r['yaw_err']) < 10.0, r


@pytest.mark.parametrize('seed', range(3))
def test_maze_with_imu(seed):
    _check(run_closed_loop(DEFAULT_MAZE, seed=seed))


@pytest.mark.parametrize('seed', range(2))
def test_long_corridors_with_imu(seed):
    """
    Pasillo de 5 celdas sin pared a la vista al principio: va a ciegas (tiempo).

    Con speed_scale medida a ~5 % (0.9 contra 0.85 real) llega bien; sin medirla
    (1.0, 18 % de error) en el primer pasillo largo cuenta una celda de más antes
    de ver la pared. Por eso hay que medir odom.speed_scale antes de la prueba.
    """
    _check(run_closed_loop(LONG_CORRIDORS, seed=10 + seed, overrides={'speed_scale': 0.9}))


def test_strong_drift_and_bias():
    """
    Un lado empuja bastante más y el IMU quedó con 1 °/s de sesgo residual.

    El robot va a 0.75 de lo pedido; speed_scale medida en 0.8 (~7 % de error).
    """
    _check(run_closed_loop(DEFAULT_MAZE, seed=5, overrides={'speed_scale': 0.8},
                           robot_kw={'drift': 0.4, 'imu_bias_dps': 1.0, 'speed_gain': 0.75}))


@pytest.mark.parametrize('seed,robot_kw,speed_scale', [
    (0, {}, 0.9),
    (10, {'drift': 0.4, 'imu_bias_dps': 1.0, 'speed_gain': 0.75}, 0.8),
])
def test_maze_8x8(seed, robot_kw, speed_scale):
    """
    El laberinto de 3.2 x 3.2 m de docs/laberinto_8x8.pdf (el que se arma de verdad).

    Tiene celdas abiertas a los costados donde el frontal no ve la pared de
    enfrente sino, si el robot va inclinado, una de la columna de al lado (ver
    _facing_corridor), y termina la exploración pasando de largo por un pasillo
    (ver _arrive: el avance no puede quedar en una celda entera al detenerse).
    """
    _check(run_closed_loop(MAZE_8X8, seed=seed, overrides={'speed_scale': speed_scale},
                           robot_kw=robot_kw, t_max=1200.0))


@pytest.mark.parametrize('seed', range(3))
def test_maze_with_esp_control(seed):
    """Firmware nuevo: rumbo, centrado y giros en la ESP (/motion/cmd)."""
    r = run_closed_loop(DEFAULT_MAZE, seed=seed, esp=True)
    assert r['esp_used'], r
    _check(r)


def test_esp_control_strong_drift_and_crosstalk():
    """
    Robot que tira para un lado y ultrasónicos con eco cruzado.

    Un lado empuja mucho más, el robot gira la mitad de lo pedido y los ultrasónicos
    reciben ecos de otro sensor el 5 % de las veces (TRIG compartido).

    El lazo de giro de la ESP mide con el giróscopo y corrige lo que los motores no
    hacen; el filtro de saltos del firmware saca los ecos cruzados.
    """
    r = run_closed_loop(DEFAULT_MAZE, seed=7, esp=True, overrides={'speed_scale': 0.8},
                        robot_kw={'drift': 0.6, 'turn_gain': 0.5, 'speed_gain': 0.75,
                                  'imu_bias_dps': 1.0, 'crosstalk': 0.05})
    assert r['esp_used'], r
    _check(r)


@pytest.mark.parametrize('seed', range(2))
def test_maze_8x8_with_esp_control(seed):
    r = run_closed_loop(MAZE_8X8, seed=seed, esp=True, overrides={'speed_scale': 0.9},
                        t_max=1200.0)
    assert r['esp_used'], r
    _check(r)


def test_long_corridors_with_esp_control():
    r = run_closed_loop(LONG_CORRIDORS, seed=10, esp=True, overrides={'speed_scale': 0.9})
    assert r['esp_used'], r
    _check(r)


def test_esp_control_at_max_speed_keeps_the_map():
    """
    A 0.40 m/s pedidos la ESP baja el avance para poder corregir el rumbo.

    Sin descontarlo, la odometría sumaba de más: mapa estirado con pasillos que no
    existen y no volvía al inicio.
    """
    r = run_closed_loop(DEFAULT_MAZE, seed=0, esp=True,
                        overrides={'v_cruise': 0.40, 'speed_scale': 0.9})
    assert r['esp_used'], r
    _check(r)


def test_front_spike_in_corridor_does_not_turn_back():
    """
    Un pico falso del frontal (0.15 s a 0.05 m) en medio de un pasillo libre.

    Antes frenaba "por pared", bloqueaba el paso de adelante para siempre y, sin
    otra salida, daba media vuelta en la segunda celda. Tiene que seguir derecho.
    """
    if not rclpy.ok():
        rclpy.init()
    corridor = [((0, i), (0, i + 1)) for i in range(5)]
    robot = Robot(Maze(corridor, cell=CONFIG['cell']), seed=1)
    node = NavigationNode()
    clock = [0.0]
    node._now = lambda: clock[0]
    node._phase_t0 = node._last_loop_t = 0.0
    node.cmd_pub = _Capture()
    node.status_pub = _Capture()
    node.tf_pub = None
    for k, v in {**CONFIG, 'reactive': True}.items():
        setattr(node, k, v)
    spike = [None]
    turned = False
    next_loop = 0.0
    while clock[0] < 1.5 + 12.0:
        if clock[0] >= 1.5 and node.mode == NavCommand.HOLD and spike[0] is None:
            node._on_cmd(NavCommand(mode=NavCommand.EXPLORE, target_color='red',
                                    reset_map=True))
        robot.step(0.005)
        clock[0] = robot.t
        us, im = robot.poll()
        if (spike[0] is None and node.cell_xy == (0, 1) and node.phase == Phase.MOVE
                and node.offset > 0.1):
            spike[0] = clock[0]
        if us is not None:
            if spike[0] is not None and clock[0] < spike[0] + 0.15:
                us = [0.05] + list(us[1:])
            node._on_us(Float32MultiArray(data=us))
        if im is not None:
            node._on_imu(imu_msg(*im))
        if clock[0] >= next_loop:
            next_loop += 1.0 / node.rate
            node._loop()
            tw = node.cmd_pub.last
            robot.cmd = (tw.linear.x, tw.angular.z) if tw is not None else (0.0, 0.0)
        turned = turned or node.phase == Phase.TURN
        assert not robot.collided
    edge_ahead = ((0, 1), (0, 2))
    node.destroy_node()
    assert spike[0] is not None
    assert not turned
    assert edge_ahead not in node.blocked
    assert robot.cell()[1] >= 3


if __name__ == '__main__':
    for name, passages in (('laberinto', DEFAULT_MAZE), ('pasillos largos', LONG_CORRIDORS),
                           ('8x8', MAZE_8X8)):
        for seed in range(3):
            r = run_closed_loop(passages, seed=seed, overrides={'speed_scale': 0.9},
                                t_max=1200.0, esp=True)
            print(f'{name:16s} ESP        seed={seed}: explorar={r["explore"]:8s} '
                  f'volver={r["back"]:8s} t={r["t_total"]:6.1f}s '
                  f'faltan={len(r["missing"])} aristas_falsas={len(r["wrong_edges"])} '
                  f'error_rumbo={r["yaw_err"]:+.1f}°')
        for imu in (True, False):
            # las dos variantes con la velocidad medida (0.9 contra 0.85 real); sin IMU,
            # además con el tiempo de giro calibrado: 90° / (1.2 rad/s x 0.7 que gira de verdad)
            over = {'speed_scale': 0.9}
            if not imu:
                over.update({'turn_mode': 'time', 'odom_mode': 'time', 'time_90': 1.87})
            for seed in range(3):
                r = run_closed_loop(passages, seed=seed, imu=imu, overrides=over, t_max=1200.0)
                print(f'{name:16s} IMU={imu!s:5s} seed={seed}: explorar={r["explore"]:8s} '
                      f'volver={r["back"]:8s} t={r["t_total"]:6.1f}s '
                      f'faltan={len(r["missing"])} aristas_falsas={len(r["wrong_edges"])} '
                      f'error_rumbo={r["yaw_err"]:+.1f}° escala_vel={r["speed_scale"]:.2f}')


def test_encoders_keep_the_map_with_wrong_speed_model():
    """
    Motores que andan al 60 % de lo que cree el modelo (batería baja, PWM a 10 kHz).

    Con la odometría por tiempo el avance sale de más; con los encoders de la ESP se
    mide. El delantero izquierdo pierde pulsos (como en el robot): queda afuera solo.
    """
    r = run_closed_loop(DEFAULT_MAZE, seed=3, esp=True, overrides={'adapt_scale': False},
                        robot_kw={'speed_gain': 0.6})
    assert r['esp_used'] and r['enc_used'], r
    _check(r)


def test_without_encoders_falls_back_to_time_odometry():
    r = run_closed_loop(DEFAULT_MAZE, seed=0, esp=True, overrides={'speed_scale': 0.9},
                        robot_kw={'encoders': False})
    assert r['esp_used'] and not r['enc_used'], r
    _check(r)
