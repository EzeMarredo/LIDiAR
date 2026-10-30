"""
Tests de la máquina de estados de la misión contra un mundo falso (sin ROS).

FakeWorld imita lo que importa de navigation_node y manipulation_node:
    - NavStatus se publica a 10 Hz y conserva el último estado terminal; el
      estado "en curso" aparece recién un rato después de la orden (como el nodo
      real, que lo actualiza en la próxima decisión). Eso prueba el filtro de
      mensajes viejos.
    - /perception/cube llega a 10 Hz solo con el robot frente al cubo.
    - /pick_place tarda unos segundos y puede fallar.
"""

from caid_mission.mission_logic import (APPROACH_DONE, APPROACH_FAILED, APPROACHING, AT_START,
                                        DONE, ERROR, EXPLORED_ALL, EXPLORING, HOLDING, IDLE,
                                        Mission, MissionParams, NAV_APPROACH, NAV_EXPLORE,
                                        NAV_HOLD, NAV_RETURN, NO_ROUTE, RETURNING, TARGET_FOUND)


class FakeWorld:

    def __init__(self, findable=('red', 'green', 'blue'), approach=None, pick=None,
                 explore_time=6.0, lag=0.35, return_route=True, cube_visible=True):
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
                self.places.append((t, e.color))
                self.action_end = (t + 2.0, True, 'cubo depositado')
            elif e.kind == 'cancel_action':
                self.action_end = None

    @staticmethod
    def _pop(d, color):
        seq = d.get(color, [])
        return seq.pop(0) if seq else True

    def _nav(self, e, t):
        self.at_cube = None
        self.nav_color = e.color
        if e.mode == NAV_HOLD:
            self.plan = [(t + 0.05, HOLDING)]
        elif e.mode == NAV_EXPLORE:
            end = TARGET_FOUND if e.color in self.findable else EXPLORED_ALL
            self.plan = [(t + self.lag, EXPLORING), (t + self.explore_time, end)]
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
                m.on_cube(self.at_cube, t)
        if self.action_end and self.action_end[0] <= t:
            _, ok, msg = self.action_end
            self.action_end = None
            eff += m.on_action_done(ok, msg, t)
        eff += m.tick(t)
        self.apply(eff, t)


def run(world, params=None, t_end=400.0, stop_at=None):
    m = Mission(params or MissionParams())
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
    assert [c for _, c in w.places] == ['red', 'green', 'blue']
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
    m, _ = run(w, MissionParams(max_explore_attempts=2, retry_skipped=False))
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
    m, _ = run(w, MissionParams(retry_skipped=False))
    resets = [r for r in w.resets if r[0] == NAV_EXPLORE]
    # rojo no está: el robot quedó adentro, el verde sale de ahí (sin reset_pose)
    assert resets[0] == (NAV_EXPLORE, 'red', True, False)
    assert resets[1] == (NAV_EXPLORE, 'green', False, False)


def test_time_limit_returns_home_when_not_carrying():
    w = FakeWorld(explore_time=60.0)
    p = MissionParams(time_limit=100.0, return_margin=30.0)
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
    m, _ = run(w, MissionParams(max_grasp_attempts=2, retry_skipped=False))
    assert m.state == DONE
    assert w.picks == []
    assert m.delivered == []


def test_stale_filter_unit():
    """Un APPROACH_DONE viejo justo después de mandar APPROACH no cuenta."""
    m = Mission()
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
