"""Odometría con encoders de la ESP (esp_motion.EspOdom = odom.c)."""

import math

from caid_navigation.esp_motion import EspOdom, M_PER_TICK


def _run(odom, ticks_per_step, steps, yaw=0.0, gz=0.0):
    t = [0, 0, 0, 0]
    odom.update(list(t), yaw, True, gz, 0.01)
    for _ in range(steps):
        t = [a + b for a, b in zip(t, ticks_per_step)]
        odom.update(list(t), yaw, True, gz, 0.01)
    return odom


ONE = (1.0, 1.0, 1.0, 1.0)


def test_straight_with_all_wheels():
    o = _run(EspOdom(use_mask=0x0F, pulses_per_slot=ONE), [1, 1, 1, 1], 100)
    assert math.isclose(o.dist, 100 * M_PER_TICK, rel_tol=1e-6)
    assert o.mask == 0x0F


def test_bad_front_left_is_dropped():
    # FL cuenta la mitad de menos de la mitad: queda afuera y no achica el avance
    o = EspOdom(use_mask=0x0F, pulses_per_slot=ONE)
    t = [0, 0, 0, 0]
    o.update(list(t), 0.0, True, 0.0, 0.01)
    for k in range(200):
        t = [t[0] + (1 if k % 4 == 0 else 0), t[1] + 1, t[2] + 1, t[3] + 1]
        o.update(list(t), 0.0, True, 0.0, 0.01)
    assert o.mask == 0x0E
    # después de la primera ventana el avance sale de las ruedas sanas
    assert o.dist > 0.9 * 200 * M_PER_TICK


def test_backwards_is_negative_and_pose_follows_yaw():
    o = _run(EspOdom(pulses_per_slot=ONE), [-1, -1, -1, -1], 50, yaw=math.pi / 2)
    assert o.dist < 0
    assert abs(o.x) < 1e-6 and math.isclose(o.y, o.dist, rel_tol=1e-6)


def test_turn_in_place_does_not_advance():
    o = _run(EspOdom(pulses_per_slot=ONE), [-1, 1, -1, 1], 100, gz=2.0)
    assert abs(o.dist) < 1e-9


def test_one_side_only_counts_when_going_straight():
    o = _run(EspOdom(use_mask=0x0A), [0, 1, 0, 1], 50, gz=0.0)     # solo el lado derecho
    assert math.isclose(o.dist, 50 * M_PER_TICK, rel_tol=1e-6)
    o = _run(EspOdom(use_mask=0x0A), [0, 1, 0, 1], 50, gz=2.0)     # girando: no avanza
    assert o.dist == 0.0


def test_wheel_counting_double_is_dropped():
    # pista 2/12: RL contaba el doble (rebotes); FR y RR coinciden
    o = _run(EspOdom(use_mask=0x0E, pulses_per_slot=ONE), [0, 1, 2, 1], 100)
    assert o.mask == 0x0A                         # FR y RR
    assert o.dist < 1.1 * 100 * M_PER_TICK


def test_two_wheels_that_disagree_give_no_odometry():
    # FR suelto y RL contando el doble: no se sabe cuál de las dos está bien
    o = _run(EspOdom(use_mask=0x0E, pulses_per_slot=ONE), [0, 0, 2, 1], 100)
    assert o.mask == 0


def test_turning_does_not_drop_good_wheels():
    o = _run(EspOdom(use_mask=0x0E, pulses_per_slot=ONE), [0, 1, 2, 1], 100)
    assert o.mask == 0x0A                                            # FR y RR sanas
    _run(o, [0, 3, -2, 1], 100, gz=2.0)                              # giro: patinan
    assert o.mask == 0x0A


def test_rear_left_counting_double_is_used_as_third_reference():
    # 20 ranuras pero un pulso por borde: con 2 pulsos por ranura vuelve a coincidir
    o = _run(EspOdom(use_mask=0x0E), [0, 1, 2, 1], 100)
    assert o.mask == 0x0E
    assert math.isclose(o.dist, 100 * M_PER_TICK, rel_tol=0.05)


def test_fwd_boosts_when_wheels_do_not_turn():
    # pista 2/12: FWD a 0.06 m/s y las ruedas quietas 30 s (PWM a 10 kHz)
    from caid_navigation.esp_motion import EspMotion, FWD
    esp = EspMotion()
    esp.command([1.0, float(FWD), 0.06, 0.0, 0.0, 0.0], 0.0)
    t, outs = 0.0, []
    for _ in range(150):                              # 1.5 s sin pulsos de encoder
        t += 0.01
        esp.command([1.0, float(FWD), 0.06, 0.0, 0.0, 0.0], t)
        outs.append(esp.step(t, 0.01, (0.0, 0.0), (1.0, 0.3, 0.3), enc=[0, 0, 0, 0])[0])
    assert outs[-1] > 0.2                             # subió hasta que se mueva
