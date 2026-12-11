"""Acercamiento fino al cubo con el ultrasónico frontal (6.0-6.5 cm)."""

import random

from caid_navigation import esp_motion
from caid_navigation.esp_motion import EspMotion
import pytest


def _creep(start, breakaway=700, coast=0.01, seed=0, t_max=20.0):
    """Robot que no se mueve con menos de 'breakaway' de potencia y sigue 'coast' s."""
    rnd = random.Random(seed)
    esp = EspMotion()
    t, d, cycles, next_us, reading = 0.0, start, 0, 0.0, start
    v_now, coast_until = 0.0, -1.0
    esp.command([1.0, esp_motion.APPROACH, 0.063, 0.060, 0.065], t)
    while t < t_max:
        if t >= next_us:                        # frontal a ~15 Hz, con ruido
            next_us += 0.065
            reading = d + rnd.gauss(0.0, 0.0008)
            cycles += 1
        if round(t * 100) % 5 == 0:             # la navegación la reenvía a 20 Hz
            esp.command([1.0, esp_motion.APPROACH, 0.063, 0.060, 0.065], t)
        out = esp.step(t, 0.01, (0.0, 0.0), (reading, None, None), us_cycles=cycles)
        if out and out[0] == 'duty':
            v_now = out[2] * 0.29 * out[1] / 1023.0 if out[1] >= breakaway else 0.0
            coast_until = t + coast
        elif t > coast_until:
            v_now = 0.0
        d -= v_now * 0.01
        t += 0.01
        if esp.status == esp_motion.ST_DONE:
            return d, t
    return d, None


@pytest.mark.parametrize('start,breakaway,seed', [
    (0.25, 600, 0), (0.25, 800, 1), (0.12, 950, 2), (0.04, 700, 3)])
def test_creep_ends_inside_window(start, breakaway, seed):
    d, t = _creep(start, breakaway=breakaway, seed=seed)
    assert t is not None, f'no terminó (quedó en {d * 100:.1f} cm)'
    assert 0.0595 <= d <= 0.0655, f'{d * 100:.2f} cm'


rclpy = pytest.importorskip('rclpy')
msgs = pytest.importorskip('caid_interfaces.msg')


def test_navigation_hands_final_approach_to_esp():
    from caid_navigation.navigation_node import NavigationNode, Phase
    from std_msgs.msg import Float32MultiArray
    if not rclpy.ok():
        rclpy.init()
    n = NavigationNode()
    clock = [10.0]
    n._now = lambda: clock[0]
    n.on_esp, n.app_us = True, True
    n._on_motion_state(Float32MultiArray(data=[0.0] * 8))
    n._on_cmd(msgs.NavCommand(mode=msgs.NavCommand.APPROACH, target_color='red'))
    n.front, n._front_steady = 0.20, 5
    n._step_approach(0.05, 0)
    req = n._esp_req
    assert int(req[1]) == esp_motion.APPROACH and abs(req[2] - 0.063) < 1e-6
    done = [req[0], 4.0, float(esp_motion.ST_DONE)] + [0.0] * 5
    n._on_motion_state(Float32MultiArray(data=done))
    n._step_approach(0.05, 0)
    assert n.status == msgs.NavStatus.APPROACH_DONE and n.phase == Phase.HOLD
    n.destroy_node()


def _side_node():
    from caid_navigation.navigation_node import NavigationNode
    from std_msgs.msg import Float32, Float32MultiArray
    if not rclpy.ok():
        rclpy.init()
    n = NavigationNode()
    clock = [10.0]
    n._now = lambda: clock[0]
    n.on_esp, n.app_mode, n.side_cam_pan = True, 'side', -140.0
    n._on_motion_state(Float32MultiArray(data=[0.0] * 8))
    n._on_pan_state(Float32(data=0.0))
    n._on_cmd(msgs.NavCommand(mode=msgs.NavCommand.APPROACH, target_color='red'))
    return n, clock


def _drive_side(n, clock, cube_x, lateral, t_max=30.0):
    """Robot que avanza 3 cm por pulso (empujón del firmware); el derecho ve el cubo."""
    from std_msgs.msg import Float32, Float32MultiArray
    x, t_end = 0.0, clock[0] + t_max
    n.cubes['red'] = (clock[0], 0.25, -0.15)          # cerca: pasa a los pulsos
    last_v = 0.0
    while clock[0] < t_end and n._side_phase in (None, 'creep'):
        tw = n._step_approach_side(0.05, clock[0])
        v = tw.linear.x if tw is not None else 0.0
        if v and not last_v:
            x += 0.03 if v > 0 else -0.03            # cada pulso: ~3 cm
        last_v = v
        clock[0] += 0.05
        if round(clock[0] * 20) % 2 == 0:            # ultrasónicos a 10 Hz
            r = lateral if abs(cube_x - x) < 0.025 else 0.30
            n._on_us(Float32MultiArray(data=[1.0 - x, 0.30, r]))
            n._on_motion_state(Float32MultiArray(data=[0.0] * 8))
            n._on_pan_state(Float32(data=n.pan_deg))     # camera_node sigue publicando
    return x


def test_side_creep_stops_with_cube_beside():
    n, clock = _side_node()
    x = _drive_side(n, clock, cube_x=0.20, lateral=0.085)
    assert n._side_phase == 'confirm' and abs(x - 0.20) < 0.03
    n.destroy_node()


def test_side_creep_gives_up_if_cube_never_appears():
    n, clock = _side_node()
    _drive_side(n, clock, cube_x=5.0, lateral=0.085)
    assert n.status == msgs.NavStatus.APPROACH_FAILED
    n.destroy_node()


def test_navigation_side_approach_needs_camera_to_confirm():
    from caid_navigation.navigation_node import Phase
    from std_msgs.msg import Float32, Float32MultiArray
    n, clock = _side_node()
    _drive_side(n, clock, cube_x=0.20, lateral=0.086)
    assert n._side_phase == 'confirm' and n.status != msgs.NavStatus.APPROACH_DONE
    for k in range(20):                          # la cámara gira a la derecha y se asienta
        clock[0] += 0.05
        n._on_pan_state(Float32(data=max(-140.0, -10.0 * k)))
        n._on_motion_state(Float32MultiArray(data=[0.0] * 8))
        n._step_approach_side(0.05, clock[0])
    assert n.status != msgs.NavStatus.APPROACH_DONE     # todavía no la vio
    clock[0] += 0.4
    n._on_pan_state(Float32(data=-140.0))
    n.cubes['red'] = (clock[0], 0.02, -0.17)     # la cámara a la derecha ve el cubo
    n._step_approach_side(0.05, clock[0])
    assert n.status == msgs.NavStatus.APPROACH_DONE and n.phase == Phase.HOLD
    n.destroy_node()


def test_side_approach_backs_off_from_wall_then_gives_up():
    n, clock = _side_node()
    n._front_steady = 5
    for k in range(n.side_backoffs):
        n.front = 0.12                             # pared adelante (en la pista llegó a 2 cm)
        n.cubes['red'] = (clock[0], 0.60, -0.10)
        n._step_approach_side(0.05, clock[0])
        assert n._side_phase == 'backoff'
        tw = n._step_approach_side(0.05, clock[0])
        assert tw.linear.x < 0.0                   # retrocede
        clock[0] += 3.1
        n.front = 0.45                             # se despegó de la pared
        n._step_approach_side(0.05, clock[0])      # terminó de retroceder
        assert n._side_phase is None
    n.front = 0.12
    n.cubes['red'] = (clock[0], 0.60, -0.10)
    n._step_approach_side(0.05, clock[0])
    assert n.status == msgs.NavStatus.APPROACH_FAILED
    n.destroy_node()


def _lane_run(cube_y, dist=0.80):
    """Robot que sigue el ángulo de carril en el marco del acercamiento."""
    import math
    n, clock = _side_node()
    n._sf = {'psi': 0.0, 'px': 0.0, 'py': 0.0, 'cx': dist, 'cy': cube_y}
    ang = 0.0
    while n._sf['px'] < dist - 0.20:
        ang = n._side_lane_angle()
        n._sf['py'] += 0.17 * math.sin(ang) * 0.02
        n._sf['px'] += 0.17 * math.cos(ang) * 0.02
    y = n._sf['py']
    n.destroy_node()
    return y, ang


def test_side_lane_puts_cube_at_grasp_distance_parallel():
    # cubo justo adelante: el robot se corre 16.5 cm a la izquierda y queda paralelo
    y, ang = _lane_run(cube_y=0.0)
    assert abs(y - 0.165) < 0.015, y
    assert abs(ang) < 0.06


def test_side_lane_cube_already_to_the_right():
    y, _ = _lane_run(cube_y=-0.12)
    assert abs(y - 0.045) < 0.015, y


def test_side_approach_cube_close_ahead_backs_off():
    # pista (mapa_1959): el cubo apareció a 25 cm justo adelante y avanzaba contra él
    n, clock = _side_node()
    n.front = 1.0
    n.cubes['red'] = (clock[0], 0.25, 0.0)
    tw = n._step_approach_side(0.05, clock[0])
    assert n._side_phase == 'backoff'
    tw = n._step_approach_side(0.05, clock[0])
    assert tw.linear.x < 0.0
    n.destroy_node()


def test_side_approach_keeps_going_when_cube_leaves_the_image():
    n, clock = _side_node()
    n.front = 1.0
    n.cubes['red'] = (clock[0], 0.60, -0.10)
    assert n._step_approach_side(0.05, clock[0]).linear.x > 0.0
    clock[0] += 1.0                              # se salió de la imagen: sigue con lo estimado
    assert n._step_approach_side(0.05, clock[0]).linear.x > 0.0
    clock[0] += n.side_blind + 0.1               # mucho rato sin verlo
    n._step_approach_side(0.05, clock[0])
    assert n.status == msgs.NavStatus.APPROACH_FAILED
    n.destroy_node()


def test_deposit_aims_at_basket_zone_stops_with_front_and_backs_out():
    # En el inicio: apunta a la zona de su color, frena con el frontal y el RETURN
    # siguiente retrocede todo lo que avanzó (queda en el inicio, sin celdas nuevas).
    from caid_navigation.navigation_node import NavigationNode, Phase, START
    from geometry_msgs.msg import Point
    from std_msgs.msg import Float32MultiArray
    if not rclpy.ok():
        rclpy.init()
    n = NavigationNode()
    clock = [10.0]
    n._now = lambda: clock[0]
    n.on_esp = True
    n._on_motion_state(Float32MultiArray(data=[0.0] * 8))
    n._imu_ok = lambda: True
    n._yaw_now = lambda: 0.0
    n.yaw_target = 0.0
    n._on_cmd(msgs.NavCommand(mode=msgs.NavCommand.DEPOSIT, target_color='red'))
    assert n.phase == Phase.APPROACH and n.status == msgs.NavStatus.APPROACHING
    n.front, n._front_steady = None, 0
    n._step_approach(0.05, 0)                        # sin ver el canasto: espera
    assert n._esp_req is None or int(n._esp_req[1]) != esp_motion.FWD
    d = msgs.DepositDetection(found=True, position_valid=True, color='red',
                              position=Point(x=0.59, y=-0.13, z=0.0))
    d.header.stamp.sec = 10
    n._on_deposit(d)
    n._denc = 0.30                                   # avanzó 30 cm (encoders)
    n._enc_ok = lambda: True
    n._step_approach(0.05, 0)
    assert int(n._esp_req[1]) == esp_motion.FWD and n._app_yaw < 0.0   # a la derecha
    n._denc = 0.0
    n.front, n._front_steady = 0.15, 5               # el frontal ya mide la pared
    clock[0] += 0.1
    n._step_approach(0.05, 0)
    req = n._esp_req
    assert int(req[1]) == esp_motion.APPROACH and abs(req[2] - n.dep_us_target) < 1e-6
    done = [req[0], 4.0, float(esp_motion.ST_DONE)] + [0.0] * 5
    n._on_motion_state(Float32MultiArray(data=done))
    n._step_approach(0.05, 0)
    assert n.status == msgs.NavStatus.APPROACH_DONE
    assert n.cell_xy == START and n.offset == pytest.approx(0.30)   # no cambió de celda
    n._on_cmd(msgs.NavCommand(mode=msgs.NavCommand.RETURN))
    assert n.phase == Phase.BACKUP and not n._dep    # vuelve marcha atrás lo avanzado
    n.destroy_node()


def test_deposit_gives_up_without_seeing_basket():
    from caid_navigation.navigation_node import NavigationNode
    from std_msgs.msg import Float32MultiArray
    if not rclpy.ok():
        rclpy.init()
    n = NavigationNode()
    clock = [10.0]
    n._now = lambda: clock[0]
    n.on_esp = True
    n._on_motion_state(Float32MultiArray(data=[0.0] * 8))
    n._on_cmd(msgs.NavCommand(mode=msgs.NavCommand.DEPOSIT, target_color='blue'))
    clock[0] += n.dep_wait + 0.1
    n._step_approach(0.05, 0)
    assert n.status == msgs.NavStatus.APPROACH_FAILED
    n.destroy_node()


def test_deposit_stops_by_camera_when_front_does_not_measure():
    from caid_navigation.navigation_node import NavigationNode
    from geometry_msgs.msg import Point
    from std_msgs.msg import Float32MultiArray
    if not rclpy.ok():
        rclpy.init()
    n = NavigationNode()
    clock = [10.0]
    n._now = lambda: clock[0]
    n.on_esp = True
    n._on_motion_state(Float32MultiArray(data=[0.0] * 8))
    n._imu_ok, n._yaw_now, n.yaw_target = (lambda: True), (lambda: 0.0), 0.0
    n._enc_ok = lambda: True
    n._on_cmd(msgs.NavCommand(mode=msgs.NavCommand.DEPOSIT, target_color='green'))
    n.front, n._front_steady = None, 0               # el frontal no lo mide
    d = msgs.DepositDetection(found=True, position_valid=True, color='green',
                              position=Point(x=0.30, y=0.0, z=0.0))
    n._on_deposit(d)
    n._denc = 0.0
    n._step_approach(0.05, 0)
    assert n.status == msgs.NavStatus.APPROACHING     # cámara: 30 - 8 = 22 cm
    clock[0] += 2.0                                   # detección vieja: sigue con lo avanzado
    n._denc = 0.17
    n._step_approach(0.05, 0)                          # 30 - 17 - 8 = 5 cm
    assert n.status == msgs.NavStatus.APPROACH_DONE
    assert 'cámara' in n.detail
    n.destroy_node()


def test_cube_approach_stops_by_camera_when_front_misses_cube():
    from caid_navigation.navigation_node import NavigationNode
    from geometry_msgs.msg import Point
    from std_msgs.msg import Float32MultiArray
    if not rclpy.ok():
        rclpy.init()
    n = NavigationNode()
    clock = [10.0]
    n._now = lambda: clock[0]
    n.on_esp, n.app_us, n.app_stop_early = True, True, 0.0
    n._on_motion_state(Float32MultiArray(data=[0.0] * 8))
    n._imu_ok, n._yaw_now, n.yaw_target = (lambda: True), (lambda: 0.0), 0.0
    n._enc_ok = lambda: True
    n._on_cmd(msgs.NavCommand(mode=msgs.NavCommand.APPROACH, target_color='red'))
    n.front, n._front_steady = 0.60, 5               # el haz pasa de largo: lee la pared
    c = msgs.CubeDetection(found=True, position_valid=True, color='red', confidence=0.9,
                           position=Point(x=0.30, y=0.0, z=0.0))
    n._on_cube(c)
    n._denc = 0.0
    n._step_approach(0.05, 0)
    assert n.status == msgs.NavStatus.APPROACHING     # cámara: 30 - 8 = 22 cm
    clock[0] += 0.3
    n._denc = 0.15
    n._step_approach(0.05, 0)                          # suma lo avanzado (sigue derecho)
    n._denc = 0.0
    n._step_approach(0.05, 0)                          # 30 - 15 - 8 = 7 cm: falta
    assert n.status == msgs.NavStatus.APPROACHING
    n._denc = 0.02
    n._step_approach(0.05, 0)
    n._denc = 0.0
    n._step_approach(0.05, 0)                          # 30 - 17 - 8 = 5 cm: llegó
    assert n.status == msgs.NavStatus.APPROACH_DONE and 'cámara' in n.detail
    n.destroy_node()
