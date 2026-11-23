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

from caid_navigation.maze_physics import DEFAULT_MAZE, Maze, Robot  # noqa: E402,I100
from caid_navigation.navigation_node import NavigationNode, Phase  # noqa: E402
from std_msgs.msg import Float32MultiArray                       # noqa: E402

NavCommand, NavStatus = msgs.NavCommand, msgs.NavStatus

# mismos valores que navigation_node en caid_params.yaml (el nodo del test se
# crea sin el yaml, con los valores por defecto del código)
CONFIG = {'cell': 0.40, 'side_wall': 0.25, 'front_wall': 0.30, 'front_stop': 0.07,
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

    def publish(self, msg):
        self.last = msg


def run_closed_loop(passages, seed=0, imu=True, overrides=None, t_max=400.0, robot_kw=None):
    """Explora y vuelve. Devuelve un dict con el resultado (no hace asserts)."""
    if not rclpy.ok():
        rclpy.init()
    maze = Maze(passages, cell=CONFIG['cell'])
    robot = Robot(maze, seed=seed, imu=imu, **(robot_kw or {}))
    node = NavigationNode()
    clock = [0.0]
    node._now = lambda: clock[0]
    node._phase_t0 = node._last_loop_t = 0.0
    node.cmd_pub = _Capture()
    node.status_pub = _Capture()
    node.tf_pub = None
    for k, v in {**CONFIG, **(overrides or {})}.items():
        setattr(node, k, v)

    def spin(until, t_limit):
        next_loop = clock[0]
        while clock[0] < t_limit:
            robot.step(0.005)
            clock[0] = robot.t
            us, im = robot.poll()
            if us is not None:
                node._on_us(Float32MultiArray(data=us))
            if im is not None:
                node._on_imu(Float32MultiArray(data=im))
            if clock[0] >= next_loop:
                next_loop += 1.0 / node.rate
                node._loop()
                tw = node.cmd_pub.last
                robot.cmd = (tw.linear.x, tw.angular.z) if tw is not None else (0.0, 0.0)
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
        'speed_scale': node.speed_scale}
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


if __name__ == '__main__':
    for name, passages in (('laberinto', DEFAULT_MAZE), ('pasillos largos', LONG_CORRIDORS)):
        for imu in (True, False):
            # las dos variantes con la velocidad medida (0.9 contra 0.85 real); sin IMU,
            # además con el tiempo de giro calibrado: 90° / (1.2 rad/s x 0.7 que gira de verdad)
            over = {'speed_scale': 0.9}
            if not imu:
                over.update({'turn_mode': 'time', 'odom_mode': 'time', 'time_90': 1.87})
            for seed in range(3):
                r = run_closed_loop(passages, seed=seed, imu=imu, overrides=over)
                print(f'{name:16s} IMU={imu!s:5s} seed={seed}: explorar={r["explore"]:8s} '
                      f'volver={r["back"]:8s} t={r["t_total"]:6.1f}s '
                      f'faltan={len(r["missing"])} aristas_falsas={len(r["wrong_edges"])} '
                      f'error_rumbo={r["yaw_err"]:+.1f}° escala_vel={r["speed_scale"]:.2f}')
