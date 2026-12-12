"""
Tests de la máquina de estados de la misión contra un mundo falso (sin ROS).

FakeWorld imita lo que importa de navigation_node y manipulation_node:
    - NavStatus se publica a 10 Hz y conserva el último estado terminal; el
      estado "en curso" aparece recién un rato después de la orden (como el nodo
      real, que lo actualiza en la próxima decisión). Eso prueba el filtro de
      mensajes viejos.
    - /perception/cube llega a 10 Hz solo con el robot frente al cubo.
    - /pick_place tarda unos segundos y puede fallar.
    - Flechas (arrow_script) y cubos en el camino (side_cubes) para la estrategia
      'first_arrow' y el desvío oportunista.

Los tests de robustez de la FSM corren con strategy='fixed' (orden fijo); los
de la estrategia nueva, con los parámetros por defecto.
"""

from caid_mission.mission_logic import (APPROACH_DONE, APPROACH_FAILED, APPROACHING, AT_START,
                                        DONE, ERROR, EXPLORED_ALL, EXPLORING, HOLDING, IDLE,
                                        Mission, MissionParams, NAV_APPROACH, NAV_EXPLORE,
                                        NAV_HOLD, NAV_RETURN, NO_ROUTE, RETURNING, TARGET_FOUND)


class FakeWorld:

    def __init__(self, findable=('red', 'green', 'blue'), approach=None, pick=None,
                 explore_time=6.0, lag=0.35, return_route=True, cube_visible=True,
                 arrow_script=None, side_cubes=None, place=None):
        self.findable = set(findable)
        self.approach = dict(approach or {})     # color -> lista de True/False por intento
        self.pick = dict(pick or {})             # color -> lista de True/False por intento
        self.explore_time = explore_time
        self.lag = lag
        self.return_route = return_route
        self.cube_visible = cube_visible
        self.nav_state = HOLDING
        self.nav_color = ''
        self.plan = []                           # [(t, state)]
        self.at_cube = None                      # color frente al que está el robot
        self.action_end = None                   # (t, ok, msg)
        self.commands = []
        self.picks = []
        self.places = []
        self.resets = []
        # EXPLORE de color k -> listas de flechas que aparecen 1 s después (una por EXPLORE)
        self.arrow_script = {k: [list(x) for x in v] for k, v in (arrow_script or {}).items()}
        # EXPLORE de color k -> (color del cubo en el camino, demora, distancia), una vez
        self.side_cubes = dict(side_cubes or {})
        self.place_ok = list(place or [])
        self.arrow_events = []                   # [(t, color)]
        self.side = None                         # (t desde, color, distancia) mientras explora

    def apply(self, effects, t):
        for e in effects:
            if e.kind == 'nav':
                self.commands.append((t, e.mode, e.color))
                self.resets.append((e.mode, e.color, e.reset_map, e.reset_pose))
                self._nav(e, t)
            elif e.kind == 'pick':
                ok = self._pop(self.pick, e.color)
                self.picks.append((t, e.color))
                self.action_end = (t + 3.0, ok, 'ok' if ok else 'no veo el cubo en la pinza')
            elif e.kind == 'place':
                self.places.append((t, e.color, e.fallback))
                ok = self.place_ok.pop(0) if self.place_ok else True
                self.action_end = (t + 2.0, ok, 'cubo depositado' if ok else 'fuera de alcance')
            elif e.kind == 'cancel_action':
                self.action_end = None

    @staticmethod
    def _pop(d, color):
        seq = d.get(color, [])
        return seq.pop(0) if seq else True

    def _nav(self, e, t):
        self.at_cube = None
        self.side = None
        self.nav_color = e.color
        if e.mode == NAV_HOLD:
            self.plan = [(t + 0.05, HOLDING)]
        elif e.mode == NAV_EXPLORE:
            end = TARGET_FOUND if e.color in self.findable else EXPLORED_ALL
            self.plan = [(t + self.lag, EXPLORING), (t + self.explore_time, end)]
            script = self.arrow_script.get(e.color)
            if script:
                self.arrow_events += [(t + 1.0, c) for c in script.pop(0)]
            if e.color in self.side_cubes:
                color, delay, rng = self.side_cubes.pop(e.color)
                self.side = (t + delay, color, rng)
        elif e.mode == NAV_APPROACH:
            ok = self._pop(self.approach, e.color)
            self.plan = [(t + 0.05, APPROACHING),
                         (t + 2.0, APPROACH_DONE if ok else APPROACH_FAILED)]
            if ok:
                self._cube_from = t + 2.0
                self._cube_color = e.color
        elif e.mode == NAV_RETURN:
            end = AT_START if self.return_route else NO_ROUTE
            self.plan = [(t + self.lag, RETURNING), (t + 5.0, end)]

    def step(self, m, t):
        eff = []
        while self.plan and self.plan[0][0] <= t:
            _, self.nav_state = self.plan.pop(0)
            if self.nav_state == APPROACH_DONE and self.cube_visible:
                self.at_cube = self._cube_color
        if round(t * 20) % 2 == 0:                       # 10 Hz
            eff += m.on_nav_status(self.nav_state, t, self.nav_color)
            if self.at_cube:
                eff += m.on_cube(self.at_cube, t)
            if self.side and t >= self.side[0]:
                eff += m.on_cube(self.side[1], t, self.side[2])
            for ev in [a for a in self.arrow_events if a[0] <= t]:
                self.arrow_events.remove(ev)
                eff += m.on_arrow(ev[1], t)
        if self.action_end and self.action_end[0] <= t:
            _, ok, msg = self.action_end
            self.action_end = None
            eff += m.on_action_done(ok, msg, t)
        eff += m.tick(t)
        self.apply(eff, t)


def fixed(**kw):
    return MissionParams(strategy='fixed', opportunistic=False, **kw)


def run(world, params=None, t_end=400.0, stop_at=None):
    m = Mission(params or fixed())
    t = 0.0
    world.apply(m.on_start(t), t)
    while t < t_end and m.state not in (DONE, ERROR, IDLE):
        t = round(t + 0.05, 2)
        if stop_at is not None and t >= stop_at:
            world.apply(m.on_stop(t), t)
            break
        world.step(m, t)
    return m, t


def test_happy_path_three_cubes():
    w = FakeWorld()
    m, t = run(w)
    assert m.state == DONE
    assert m.delivered == ['red', 'green', 'blue']
    assert [c for _, c in w.picks] == ['red', 'green', 'blue']
    assert [c for _, c, _ in w.places] == ['red', 'green', 'blue']
    # primer viaje borra el mapa; viajes 2 y 3 salen del inicio con reset_pose
    explores = [r for r in w.resets if r[0] == NAV_EXPLORE]
    assert explores == [(NAV_EXPLORE, 'red', True, False), (NAV_EXPLORE, 'green', False, True),
                        (NAV_EXPLORE, 'blue', False, True)]
    assert w.commands[-1][1] == NAV_HOLD                 # termina quieto


def test_stale_terminal_status_is_not_taken_as_answer():
    # tras APPROACH_FAILED, el reintento recibe primero el FAILED viejo (lag): no debe
    # contarlo como una segunda falla
    w = FakeWorld(approach={'red': [False, True]}, lag=0.5)
    m, _ = run(w)
    assert m.state == DONE and 'red' in m.delivered
    approaches = [c for c in w.commands if c[1] == NAV_APPROACH and c[2] == 'red']
    assert len(approaches) == 2


def test_lost_cube_is_explored_again_then_skipped():
    w = FakeWorld(approach={'green': [False, False]})
    m, _ = run(w, fixed(max_explore_attempts=2, retry_skipped=False))
    assert m.state == DONE
    assert m.delivered == ['red', 'blue']
    green_explores = [c for c in w.commands if c[1] == NAV_EXPLORE and c[2] == 'green']
    assert len(green_explores) == 2
    # el EXPLORE del reintento NO resetea la pose (el robot está a mitad del laberinto)
    green_resets = [r for r in w.resets if r[0] == NAV_EXPLORE and r[1] == 'green']
    assert green_resets[1][3] is False


def test_failed_grasp_reapproaches_then_succeeds():
    w = FakeWorld(pick={'blue': [False, True]})
    m, _ = run(w)
    assert m.state == DONE and m.delivered == ['red', 'green', 'blue']
    assert [c for _, c in w.picks].count('blue') == 2


def test_cube_not_found_is_skipped_and_retried_at_the_end():
    w = FakeWorld(findable=('red', 'blue'))
    m, _ = run(w)
    assert m.state == DONE
    assert m.delivered == ['red', 'blue']
    assert m.skipped == ['green']
    greens = [c for c in w.commands if c[1] == NAV_EXPLORE and c[2] == 'green']
    assert len(greens) == 2                              # el intento normal + la vuelta extra


def test_explored_all_continues_without_reset_pose():
    w = FakeWorld(findable=('green', 'blue'))
    m, _ = run(w, fixed(retry_skipped=False))
    resets = [r for r in w.resets if r[0] == NAV_EXPLORE]
    # rojo no está: el robot quedó adentro, el verde sale de ahí (sin reset_pose)
    assert resets[0] == (NAV_EXPLORE, 'red', True, False)
    assert resets[1] == (NAV_EXPLORE, 'green', False, False)


def test_time_limit_returns_home_when_not_carrying():
    w = FakeWorld(explore_time=60.0)
    p = fixed(time_limit=100.0, return_margin=30.0)
    m, t = run(w, p)
    assert m.state == DONE
    assert any(c[1] == NAV_RETURN for c in w.commands)
    assert t < 100.0 + 10.0


def test_stop_holds_and_goes_idle():
    w = FakeWorld()
    m, _ = run(w, stop_at=3.0)
    assert m.state == IDLE
    assert w.commands[-1][1] == NAV_HOLD


def test_no_route_home_is_an_error():
    w = FakeWorld(return_route=False)
    m, _ = run(w)
    assert m.state == ERROR
    assert w.commands[-1][1] == NAV_HOLD


def test_grasp_waits_for_a_fresh_detection():
    # navegación dice APPROACH_DONE pero percepción no ve el cubo: no se manda PICK a ciegas
    w = FakeWorld(cube_visible=False)
    m, _ = run(w, fixed(max_grasp_attempts=2, retry_skipped=False))
    assert m.state == DONE
    assert w.picks == []
    assert m.delivered == []


def test_stale_filter_unit():
    """Un APPROACH_DONE viejo justo después de mandar APPROACH no cuenta."""
    m = Mission(fixed())
    m.on_start(0.0)                                   # manda EXPLORE red
    m.on_nav_status(EXPLORING, 0.5, 'red')
    eff = m.on_nav_status(TARGET_FOUND, 5.0, 'red')   # -> APPROACH
    assert eff[0].mode == NAV_APPROACH
    m.on_nav_status(APPROACHING, 5.2, 'red')
    m.on_nav_status(APPROACH_DONE, 7.0, 'red')        # -> GRASP
    m.on_cube('red', 7.5)
    eff = m.tick(7.5)
    assert eff and eff[0].kind == 'pick'
    eff = m.on_action_done(False, 'falló', 10.0)      # -> APPROACH otra vez
    assert eff[0].mode == NAV_APPROACH
    # llega el APPROACH_DONE viejo (antes de que navegación procese la orden)
    assert m.on_nav_status(APPROACH_DONE, 10.1, 'red') == []
    assert m.state == 2                               # sigue en APPROACH
    # ...y si navegación nunca pasa por APPROACHING, se acepta tras el tiempo de gracia
    m.on_nav_status(APPROACH_DONE, 10.1 + m.p.stale_grace + 0.1, 'red')
    assert m.state == 3                               # GRASP


# ------------------------------------------------------------------ estrategia 'first_arrow'
def _explores(w):
    return [r for r in w.resets if r[0] == NAV_EXPLORE]


def test_first_arrow_sets_the_order():
    w = FakeWorld(arrow_script={'': [['green'], ['blue']]})
    m, _ = run(w, MissionParams())
    assert m.state == DONE
    assert m.delivered == ['green', 'blue', 'red']
    assert _explores(w) == [
        (NAV_EXPLORE, '', True, False),         # viaje 1: sin color, mapa nuevo
        (NAV_EXPLORE, 'green', False, False),   # fija el color de la primera flecha
        (NAV_EXPLORE, '', False, True),         # viaje 2: sale del inicio sin color
        (NAV_EXPLORE, 'blue', False, False),
        (NAV_EXPLORE, 'red', False, True),      # queda uno solo: directo
    ]


def test_arrow_of_another_color_does_not_change_target_but_is_remembered():
    w = FakeWorld(arrow_script={'': [['green']], 'green': [['blue']]})
    m, _ = run(w, MissionParams())
    assert m.delivered == ['green', 'blue', 'red']
    ex = _explores(w)
    # mientras busca el verde ve una flecha azul: no cambia de objetivo (ningún
    # EXPLORE azul antes de entregar el verde)...
    assert ex[1] == (NAV_EXPLORE, 'green', False, False)
    assert [c for _, c in w.picks][0] == 'green'
    # ...pero el viaje 2 sale directo siguiendo el azul (ya conoce su flecha)
    assert ex[2] == (NAV_EXPLORE, 'blue', False, True)
    assert len(ex) == 4


def test_cube_on_the_way_is_delivered_then_target_resumed():
    w = FakeWorld(arrow_script={'': [['red']]}, side_cubes={'red': ('blue', 2.0, 0.5)})
    m, _ = run(w, MissionParams())
    assert m.state == DONE
    assert m.delivered == ['blue', 'red', 'green']
    ex = _explores(w)
    assert ex[:3] == [(NAV_EXPLORE, '', True, False), (NAV_EXPLORE, 'red', False, False),
                      (NAV_EXPLORE, 'red', False, True)]   # retoma el rojo desde el inicio
    assert [c for _, c in w.picks][:2] == ['blue', 'red']


def test_far_cube_does_not_divert():
    w = FakeWorld(arrow_script={'': [['red']]}, side_cubes={'red': ('blue', 2.0, 1.5)})
    m, _ = run(w, MissionParams())
    assert m.delivered[0] == 'red'


def test_cube_needs_several_detections_to_divert():
    m = Mission(MissionParams(opp_min_hits=4, opp_window=0.5))
    m.on_start(0.0)
    m.on_arrow('red', 1.0)                            # fija rojo
    assert m.color == 'red'
    for k in range(3):
        assert m.on_cube('blue', 2.0 + 0.1 * k, 0.4) == []
    eff = m.on_cube('blue', 2.3, 0.4)
    assert eff and eff[0].mode == NAV_APPROACH and eff[0].color == 'blue'
    assert m.resume == 'red'
    # detecciones espaciadas: nunca hay 4 dentro de la ventana, no se desvía
    m2 = Mission(MissionParams(opp_min_hits=4, opp_window=0.5))
    m2.on_start(0.0)
    for k in range(8):
        assert m2.on_cube('green', 1.0 + 0.3 * k, 0.4) == []


def test_opportunistic_can_be_disabled():
    w = FakeWorld(arrow_script={'': [['red']]}, side_cubes={'red': ('blue', 2.0, 0.5)})
    m, _ = run(w, MissionParams(opportunistic=False))
    assert m.delivered[0] == 'red'


def test_fixed_strategy_ignores_first_arrow():
    w = FakeWorld(arrow_script={'red': [['green']]})
    m, _ = run(w, fixed())
    assert m.delivered == ['red', 'green', 'blue']


def test_free_search_without_arrows_falls_back_to_fixed_order():
    w = FakeWorld()                                   # nunca aparece una flecha
    m, _ = run(w, MissionParams())
    assert m.state == DONE
    assert m.delivered == ['red', 'green', 'blue']
    ex = _explores(w)
    assert ex[0] == (NAV_EXPLORE, '', True, False) and ex[1][1] == 'red'


def test_failed_deposit_retries_with_fixed_pose():
    w = FakeWorld(place=[False, True])
    m, _ = run(w)
    assert m.delivered == ['red', 'green', 'blue']
    assert w.places[0] == (w.places[0][0], 'red', False)
    assert w.places[1][1:] == ('red', True)           # reintento con la postura fija


def test_skipped_color_seen_later_is_still_picked_up():
    # El azul no se encontró a tiempo (salteado). Si después aparece en el camino
    # buscando otro color, es el que falta: se desvía igual (antes se ignoraba).
    m = Mission(MissionParams(opp_min_hits=2, opp_window=0.5))
    m.on_start(0.0)
    m.on_arrow('blue', 0.5)
    m.on_nav_status(EXPLORING, 1.0, 'blue')
    m.on_nav_status(EXPLORED_ALL, 2.0, 'blue')       # recorrió todo sin ver el azul
    assert 'blue' in m.skipped and m.color != 'blue'
    m.on_nav_status(EXPLORING, 3.0, m.color)
    m.on_cube('blue', 4.0, 0.3)
    eff = m.on_cube('blue', 4.1, 0.3)
    assert eff and eff[0].mode == NAV_APPROACH and eff[0].color == 'blue'
    assert 'blue' in m.remaining and 'blue' not in m.skipped


def test_persist_keeps_arrow_color_until_cube():
    # persist: con el color fijado por la primera flecha, "recorrí todo", el timeout
    # de exploración y perder el cubo vuelven a explorar ese color (no lo saltea).
    m = Mission(MissionParams(persist=True, explore_timeout=10.0))
    m.on_start(0.0)
    m.on_arrow('green', 0.5)
    assert m.color == 'green'
    m.on_nav_status(EXPLORING, 1.0, 'green')
    eff = m.on_nav_status(EXPLORED_ALL, 2.0, 'green')
    assert eff and eff[0].mode == NAV_EXPLORE and eff[0].color == 'green'
    assert m.color == 'green' and not m.skipped
    m.on_arrow('red', 2.5)                           # otra flecha: no cambia el objetivo
    assert m.color == 'green'
    eff = m.tick(20.0)                               # timeout de EXPLORE
    assert eff and eff[0].mode == NAV_EXPLORE and eff[0].color == 'green'
    m.on_nav_status(EXPLORING, 21.0, 'green')
    m.on_nav_status(TARGET_FOUND, 22.0, 'green')
    m.on_nav_status(APPROACHING, 23.0, 'green')
    for k in range(4):                               # lo pierde una y otra vez
        eff = m.on_nav_status(APPROACH_FAILED, 24.0 + 3 * k, 'green')
        assert eff and eff[0].mode == NAV_EXPLORE and eff[0].color == 'green'
        m.on_nav_status(EXPLORING, 25.0 + 3 * k, 'green')
        m.on_nav_status(TARGET_FOUND, 25.5 + 3 * k, 'green')
        m.on_nav_status(APPROACHING, 26.0 + 3 * k, 'green')
    assert m.color == 'green' and not m.skipped and m.state not in (DONE, ERROR)


def test_persist_without_arrow_keeps_exploring():
    m = Mission(MissionParams(persist=True))
    m.on_start(0.0)
    m.on_nav_status(EXPLORING, 1.0)
    eff = m.on_nav_status(EXPLORED_ALL, 2.0)
    assert eff and eff[0].mode == NAV_EXPLORE and m.state != DONE and not m.skipped


def test_arrow_color_switches_only_with_clear_majority():
    # Primera flecha roja fija el rojo. Empate 1 a 1 con azul: se queda en rojo.
    # Recién con 2 azules más que rojas cambia. Cuadros seguidos de la misma flecha
    # (menos de arrow_gap s) cuentan una sola vez.
    m = Mission(MissionParams(persist=True))
    m.on_start(0.0)
    m.on_arrow('red', 1.0)
    assert m.color == 'red'
    for k in range(10):
        m.on_arrow('blue', 5.0 + 0.1 * k)            # la misma flecha azul, 10 cuadros
    assert m.color == 'red'
    m.on_arrow('blue', 10.0)                         # segunda azul: 2 a 1, no alcanza
    assert m.color == 'red'
    eff = m.on_arrow('blue', 15.0)                   # tercera azul: 3 a 1
    assert m.color == 'blue' and eff and eff[0].mode == NAV_EXPLORE and eff[0].color == 'blue'


# ---------------- brazo teleoperado (arm_mode manual) ----------------
def run_manual(world, params, operator, t_end=400.0):
    """operator(m, t) -> None (sigue esperando) o True/False (avisa listo / no pude)."""
    m = Mission(params)
    t = 0.0
    world.apply(m.on_start(t), t)
    while t < t_end and m.state not in (DONE, ERROR, IDLE):
        t = round(t + 0.05, 2)
        world.step(m, t)
        if m.waiting_operator():
            ans = operator(m, t)
            if ans is not None:
                world.apply(m.on_manual(ans, t), t)
    return m, t


def _after(delay):
    """Operador que avisa 'listo' delay s después de que la misión empieza a esperarlo."""
    def op(m, t):
        return True if t - m.t_state >= delay else None
    return op


def test_manual_arm_full_mission_without_pick_place():
    w = FakeWorld()
    m, _ = run_manual(w, fixed(arm_mode='manual'), _after(8.0))
    assert m.state == DONE and m.delivered == ['red', 'green', 'blue']
    assert not w.picks and not w.places           # el brazo automático nunca se usa


def test_manual_arm_waits_for_operator_without_timeout():
    # el operador tarda 2 minutos: el grasp_timeout del modo automático no aplica
    w = FakeWorld()
    m, _ = run_manual(w, fixed(arm_mode='manual', grasp_timeout=30.0), _after(120.0),
                      t_end=1200.0)
    assert m.state == DONE and m.delivered == ['red', 'green', 'blue']


def test_manual_arm_failed_grasp_reapproaches():
    w = FakeWorld()
    answers = {'red': [False, True]}

    def op(m, t):
        if t - m.t_state < 2.0:
            return None
        if m.state == 3 and answers.get(m.color):          # GRASP
            return answers[m.color].pop(0)
        return True
    m, _ = run_manual(w, fixed(arm_mode='manual'), op)
    assert m.state == DONE and m.delivered == ['red', 'green', 'blue']
    reds = [c for c in w.commands if c[1] == NAV_APPROACH and c[2] == 'red']
    assert len(reds) == 2


def test_manual_done_ignored_when_not_waiting():
    m = Mission(fixed(arm_mode='manual'))
    m.on_start(0.0)
    assert m.on_manual(True, 1.0) == []           # explorando: no hace nada
    assert m.state != DONE


# ---------------- rastro perdido (arrow_stale) ----------------
def _exploring(m, t, color):
    m.on_nav_status(EXPLORING, t, color)


def test_lost_trail_switches_to_color_seen_later():
    m = Mission(MissionParams(persist=True, arrow_stale=60.0))
    m.on_start(0.0)
    m.on_arrow('red', 1.0)
    _exploring(m, 1.5, 'red')
    m.on_arrow('green', 30.0)                        # una sola verde: no cambia todavía
    assert m.color == 'red'
    assert not m.tick(50.0)
    eff = m.tick(62.0)                               # 61 s sin flechas rojas
    assert m.color == 'green' and m.state == 1          # EXPLORE
    assert eff and eff[0].mode == NAV_EXPLORE and eff[0].color == 'green'
    assert 'red' in m.remaining and 'red' not in m.skipped


def test_lost_trail_without_other_arrows_follows_any_arrow():
    m = Mission(MissionParams(persist=True, arrow_stale=60.0))
    m.on_start(0.0)
    m.on_arrow('red', 1.0)
    _exploring(m, 1.5, 'red')
    eff = m.tick(62.0)
    assert m.color == '' and eff and eff[0].mode == NAV_EXPLORE and eff[0].color == ''
    eff = m.on_arrow('blue', 70.0)                   # la próxima flecha fija el color
    assert m.color == 'blue' and eff[0].color == 'blue'
    m2 = Mission(MissionParams(persist=True, arrow_stale=60.0))
    m2.on_start(0.0)
    m2.on_arrow('red', 1.0)
    m2.tick(62.0)
    m2.on_arrow('red', 80.0)                         # si vuelve a ver el rojo, lo retoma
    assert m2.color == 'red'


def test_trail_kept_while_arrows_of_its_color_keep_appearing():
    m = Mission(MissionParams(persist=True, arrow_stale=60.0))
    m.on_start(0.0)
    m.on_arrow('red', 1.0)
    _exploring(m, 1.5, 'red')
    for k in range(1, 6):
        m.on_arrow('red', 40.0 * k)                  # una roja cada 40 s
        assert not m.tick(40.0 * k + 30.0)
    assert m.color == 'red'


def test_stale_disabled_keeps_color():
    m = Mission(MissionParams(persist=True, arrow_stale=0.0, explore_timeout=0.0))
    m.on_start(0.0)
    m.on_arrow('red', 1.0)
    _exploring(m, 1.5, 'red')
    m.tick(500.0)
    assert m.color == 'red'


def test_grasp_without_camera_detection_when_not_needed():
    w = FakeWorld(cube_visible=False)            # de cerca la cámara no ve el cubo
    m, _ = run(w, fixed(grasp_need_cube=False))
    assert m.state == DONE and m.delivered == ['red', 'green', 'blue']


def test_last_color_is_left_for_the_end():
    m = Mission(MissionParams(last='blue'))
    m.on_start(0.0)
    assert m.pending_colors() == ['red', 'green']        # la navegación no sigue azules
    m.on_arrow('blue', 1.0)
    assert m.color == ''                                 # una flecha azul no fija el color
    assert m.on_cube('blue', 1.1, 0.5) == [] and m.on_cube('blue', 1.2, 0.5) == []
    m.on_arrow('green', 2.0)
    assert m.color == 'green'
    m.remaining = ['blue']                               # rojo y verde entregados
    assert m.eligible('blue') and m.pending_colors() == ['blue']


def test_last_color_empty_keeps_old_behaviour():
    m = Mission(MissionParams())
    m.on_start(0.0)
    m.on_arrow('blue', 1.0)
    assert m.color == 'blue'


def _at_start_carrying(p):
    from caid_mission.mission_logic import DELIVER
    m = Mission(p)
    m.on_start(0.0)
    m.color, m.carrying = 'red', True
    m._set(DELIVER, 1.0, 'llevando')
    m._nav(NAV_RETURN, 1.0)
    m.on_nav_status(RETURNING, 1.5)
    return m


def test_deposit_approach_goes_to_basket_places_and_backs_out():
    from caid_mission.mission_logic import DEPOSIT, NAV_DEPOSIT
    m = _at_start_carrying(MissionParams(deposit_approach=True, order=['red', 'green']))
    eff = m.on_nav_status(AT_START, 2.0)
    assert m.state == DEPOSIT and [e.mode for e in eff] == [NAV_DEPOSIT]
    assert eff[0].color == 'red'
    m.on_nav_status(APPROACHING, 2.5)
    eff = m.on_nav_status(APPROACH_DONE, 3.0)
    assert [e.kind for e in eff] == ['place']
    eff = m.on_action_done(True, 'ok', 4.0)
    assert m.delivered == ['red'] and [e.mode for e in eff] == [NAV_RETURN]
    assert m.state == DEPOSIT                          # todavía volviendo
    m.on_nav_status(RETURNING, 4.5)
    eff = m.on_nav_status(AT_START, 5.0)
    assert eff[0].mode == NAV_EXPLORE and eff[0].reset_pose


def test_deposit_approach_failed_places_from_where_it_is():
    from caid_mission.mission_logic import NAV_DEPOSIT
    m = _at_start_carrying(MissionParams(deposit_approach=True, order=['red', 'green']))
    assert m.on_nav_status(AT_START, 2.0)[0].mode == NAV_DEPOSIT
    m.on_nav_status(APPROACHING, 2.5)
    eff = m.on_nav_status(APPROACH_FAILED, 3.0)       # no vio el canasto
    assert [e.kind for e in eff] == ['place']
    eff = m.on_action_done(True, 'ok', 4.0)
    assert [e.mode for e in eff] == [NAV_RETURN]       # pudo haber avanzado: vuelve igual


def test_without_deposit_approach_places_right_away():
    m = _at_start_carrying(MissionParams(order=['red', 'green']))
    eff = m.on_nav_status(AT_START, 2.0)
    assert [e.kind for e in eff] == ['place']
    eff = m.on_action_done(True, 'ok', 3.0)
    assert eff[0].mode == NAV_EXPLORE


def test_deposit_approach_manual_asks_operator_at_the_basket():
    from caid_mission.mission_logic import DEPOSIT, NAV_DEPOSIT
    m = _at_start_carrying(MissionParams(deposit_approach=True, arm_mode='manual',
                                         order=['red', 'green']))
    eff = m.on_nav_status(AT_START, 2.0)
    assert m.state == DEPOSIT and [e.mode for e in eff] == [NAV_DEPOSIT]
    assert not m.waiting_operator()                   # yendo al canasto: no pide nada
    assert m.on_manual(True, 2.2) == []               # LISTO antes de tiempo: se ignora
    m.on_nav_status(APPROACHING, 2.5)
    assert m.on_nav_status(APPROACH_DONE, 3.0) == []
    assert m.waiting_operator() and 'MANUAL' in m.detail
    eff = m.on_manual(True, 4.0)
    assert m.delivered == ['red'] and [e.mode for e in eff] == [NAV_RETURN]
    assert not m.waiting_operator()                   # volviendo: no pide nada
    m.on_nav_status(RETURNING, 4.5)
    eff = m.on_nav_status(AT_START, 5.0)
    assert eff[0].mode == NAV_EXPLORE and eff[0].reset_pose
