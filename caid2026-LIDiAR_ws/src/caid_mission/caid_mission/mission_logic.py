"""
Lógica de la misión CAID 2026, sin ROS: máquina de estados finita (FSM).

La misión es la capa ejecutiva del robot: no mueve motores ni mira imágenes,
ordena a los que lo hacen (navigation_node, manipulation_node) y reacciona a
lo que informan. Por cada color de cubo:

    EXPLORE ──TARGET_FOUND──▶ APPROACH ──APPROACH_DONE──▶ GRASP ──ok──▶ DELIVER
       │                         │                          │              │
    EXPLORED_ALL              APPROACH_FAILED             falla        AT_START
       ▼                         ▼                          ▼              ▼
    (saltear color)        EXPLORE de nuevo         APPROACH de nuevo   DEPOSIT ──▶ siguiente
                           (hasta N veces)          (hasta N veces)                 color

Qué cubo buscar (strategy):
    'first_arrow'  sin color fijado, el robot explora y fija el color de la
                   primera flecha confirmada de un color pendiente; sigue ese
                   color hasta entregarlo aunque vea flechas de otros colores
                   (histéresis: evita oscilar entre objetivos). Las demás
                   flechas quedan en el mapa de navegación para los viajes
                   siguientes, y el próximo viaje arranca fijando el primer
                   color pendiente cuya flecha ya se vio.
    'fixed'        orden fijo de 'order' (comportamiento anterior).
Rastro perdido (arrow_stale): con 'first_arrow', si pasan arrow_stale s explorando
sin ver ninguna flecha del color fijado (se perdió una flecha, o el rastro era de
otro lado), se suelta ese color: si mientras tanto se vio una flecha de otro color
pendiente, pasa a ese; si no, sigue la próxima flecha o cubo que vea, de cualquier
color. El color no se saltea: si vuelve a ver una flecha suya, lo retoma.
Cubo en el camino (opportunistic): si mientras explora aparece, confirmado en
varios cuadros y a menos de opp_max_range, un cubo de OTRO color pendiente, lo
agarra, lo entrega y después retoma el color fijado. En distancia es un empate
con dejarlo para después (3 d(S,X) + d(X,Y) + d(Y,S) en los dos casos) y gana
en riesgo: el cubo está a la vista ahora.

Brazo (arm_mode):
    'auto'    agarrar y soltar con manipulation_node (/pick_place).
    'manual'  todo lo demás autónomo, el brazo lo maneja un operador: al quedar el
              cubo a distancia de agarre (y al llegar al inicio con el cubo) el robot
              se queda quieto esperando que el operador avise por /mission/manual_done
              (true = listo, false = no pude). Ver on_manual.

Entradas (eventos):  on_start, on_stop, on_nav_status, on_cube, on_arrow,
                     on_action_done, on_manual, tick
Salidas (efectos):   lista de Effect que el nodo ROS ejecuta (publicar NavCommand,
                     mandar un goal de /pick_place, cancelarlo)

Separar la lógica del nodo (puertos y adaptadores) permite testear todas las
transiciones, las fallas y los tiempos con pytest, sin levantar ROS.

Mensajes viejos. NavStatus se publica a 10 Hz y conserva el último estado
terminal: si la misión manda APPROACH justo después de un APPROACH_FAILED, el
primer status que llega puede ser el FAILED viejo. Un estado terminal solo se
acepta si es posterior a la orden y además (a) ya se vio un estado "en curso"
desde la orden, o (b) es distinto del que había antes de la orden, o (c) pasó
un tiempo de gracia sin novedades.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

# ---------------- constantes de los mensajes (mismos valores que caid_interfaces) -----------
# MissionState
IDLE, EXPLORE, APPROACH, GRASP, DELIVER, DEPOSIT, RETURN, DONE, ERROR = 0, 1, 2, 3, 4, 5, 6, 7, 255
STATE_NAMES = {IDLE: 'IDLE', EXPLORE: 'EXPLORE', APPROACH: 'APPROACH', GRASP: 'GRASP',
               DELIVER: 'DELIVER', DEPOSIT: 'DEPOSIT', RETURN: 'RETURN', DONE: 'DONE',
               ERROR: 'ERROR'}
# NavCommand.mode
NAV_HOLD, NAV_EXPLORE, NAV_APPROACH, NAV_RETURN, NAV_GOTO, NAV_DEPOSIT = 0, 1, 2, 3, 4, 5
# NavStatus.state
(HOLDING, EXPLORING, APPROACHING, RETURNING, GOING, AT_START, AT_GOAL, APPROACH_DONE,
 APPROACH_FAILED, EXPLORED_ALL, NO_ROUTE, TARGET_FOUND) = range(12)
ACTIVE_NAV = {EXPLORING, APPROACHING, RETURNING, GOING}


@dataclass
class Effect:
    """Algo que el nodo ROS tiene que hacer."""

    kind: str                      # 'nav' | 'pick' | 'place' | 'cancel_action'
    mode: int = NAV_HOLD           # 'nav': NavCommand.mode
    color: str = ''
    reset_map: bool = False
    reset_pose: bool = False
    fallback: bool = False         # 'place': usar la postura fija (reintento)


@dataclass
class MissionParams:
    order: List[str] = field(default_factory=lambda: ['red', 'green', 'blue'])
    strategy: str = 'first_arrow'      # 'first_arrow' | 'fixed' (ver docstring)
    # colores para el final (separados por coma, p. ej. 'blue'): no se fijan por
    # flecha, no se agarran en el camino y la navegación no sigue sus flechas mientras
    # quede pendiente otro color. Con los otros ya recorridos el mapa está más completo.
    last: str = ''
    opportunistic: bool = True         # agarrar cubos de otro color que aparezcan en el camino
    opp_max_range: float = 0.8         # m: solo cubos cercanos y con posición
    opp_window: float = 0.5            # s: ventana de confirmación...
    opp_min_hits: int = 4              # ...con al menos esta cantidad de detecciones
    deposit_retries: int = 1           # PLACE fallido: reintento con la postura fija
    # en el inicio se acerca al canasto de su color (NavCommand DEPOSIT), deja el cubo
    # (brazo automático: poses.place; manual: el operador) y vuelve marcha atrás al
    # inicio (RETURN). False: lo deja desde donde frenó al llegar (como antes).
    deposit_approach: bool = False
    max_explore_attempts: int = 2      # EXPLORE de un color tras APPROACH_FAILED
    max_grasp_attempts: int = 2        # APPROACH + PICK por cubo
    retry_skipped: bool = True         # al final, una vuelta más por los colores salteados
    # persist: no rendirse con el color fijado (o, sin color todavía, seguir buscando
    # una flecha). Recorrió todo, se acabó el tiempo de EXPLORE, perdió el cubo o no
    # pudo agarrarlo: vuelve a explorar en vez de saltear el color y terminar. Solo
    # time_limit (si está configurado) o /mission/stop lo cortan.
    persist: bool = False
    # Cambio de color: la primera flecha fija el objetivo; solo se cambia a otro color
    # si sus flechas le sacan switch_margin de ventaja (0 = nunca cambia). Una flecha
    # cuenta una vez por avistaje: el mismo color visto de nuevo antes de arrow_gap s
    # es la misma flecha (llega a ~10 mensajes por segundo).
    switch_margin: int = 2
    arrow_gap: float = 3.0
    # s explorando sin ver flechas del color fijado antes de soltarlo (0 = nunca)
    arrow_stale: float = 60.0
    # watchdogs por estado (s); 0 = sin límite
    explore_timeout: float = 240.0
    approach_timeout: float = 30.0
    grasp_timeout: float = 30.0
    deliver_timeout: float = 180.0
    deposit_timeout: float = 20.0
    # agarre: esperar a que el robot quede quieto y llegue una detección nueva
    grasp_settle: float = 0.4
    grasp_wait: float = 2.0
    # el agarre espera ver el cubo con la cámara. False: con la postura fija (agarre de
    # costado o frontal) el que dice dónde está el cubo es el ultrasónico (navegación);
    # de cerca la cámara puede no verlo y no se agarraba nunca.
    grasp_need_cube: bool = True
    cube_fresh: float = 0.5
    # tiempo total de la prueba (0 = sin límite) y margen para volver al inicio
    time_limit: float = 0.0
    return_margin: float = 60.0
    stale_grace: float = 1.5           # ver docstring del módulo
    # brazo: 'auto' (manipulation_node) | 'manual' (operador; ver on_manual)
    arm_mode: str = 'auto'
    manual_timeout: float = 0.0        # s esperando al operador (0 = sin límite)


@dataclass
class _Cmd:
    t: float = -1e9                    # cuándo se mandó la última orden a navegación
    pre_state: int = -1                # NavStatus antes de la orden
    seen_active: bool = False


class Mission:
    """Máquina de estados. Todos los tiempos en segundos, reloj del llamador."""

    def __init__(self, p: Optional[MissionParams] = None):
        self.p = p or MissionParams()
        self.state = IDLE
        self.detail = 'esperando /mission/start'
        self.color = ''                    # objetivo actual ('' = sin fijar todavía)
        self.remaining: List[str] = []     # colores sin entregar ni saltear, en orden
        self.skipped: List[str] = []
        self.resume: Optional[str] = None  # color fijado a retomar tras un cubo en el camino
        self.arrows_seen: List[str] = []   # colores de flechas confirmadas, por orden de aparición
        self.arrow_counts: Dict[str, int] = {}     # avistajes de flechas por color
        self.arrow_last: Dict[str, float] = {}
        self.cube_hits: Dict[str, List[float]] = {}   # detecciones cercanas recientes
        self.deposit_attempts = 0
        # DEPOSIT con deposit_approach: 'approach' (yendo al canasto), 'place' (dejando),
        # 'back' (volviendo al inicio); None = dejar desde donde está
        self.dep_phase: Optional[str] = None
        self.delivered: List[str] = []
        self.retried_skipped = False
        self.explore_attempts = 0
        self.grasp_attempts = 0
        self.first_explore = True
        self.t_start: Optional[float] = None
        self.t_state = 0.0
        self.cmd = _Cmd()
        self.nav_state = -1
        self.cube_seen: Dict[str, float] = {}       # color -> t de la última detección
        self.t_approach_done = 0.0
        self.pick_sent = False
        self.action_busy = False
        self.carrying = False
        self._color_seen = None            # para saber desde cuándo está fijado el color
        self.color_since = 0.0
        self.log: List[Tuple[float, str]] = []

    # ================= eventos =================
    def on_start(self, t: float) -> List[Effect]:
        if self.state not in (IDLE, DONE, ERROR):
            return []
        self.__init__(self.p)
        self.t_start = t
        self.remaining = list(self.p.order)
        return self._next_color(t)

    def on_stop(self, t: float) -> List[Effect]:
        eff = [Effect('nav', NAV_HOLD)]
        if self.action_busy:
            eff.append(Effect('cancel_action'))
        self._set(IDLE, t, 'detenido por el operador')
        return eff

    def on_cube(self, color: str, t: float, rng: Optional[float] = None) -> List[Effect]:
        """Cubo detectado con posición. rng: distancia (m); None = no evaluar desvío."""
        self.cube_seen[color] = t
        if rng is None or rng > self.p.opp_max_range:
            return []
        hits = [h for h in self.cube_hits.get(color, []) if t - h <= self.p.opp_window] + [t]
        self.cube_hits[color] = hits
        # también uno salteado (no se encontró a tiempo): justamente es el que falta
        pending = self.eligible(color)
        if (self.state != EXPLORE or color == self.color or not pending
                or len(hits) < self.p.opp_min_hits):
            return []
        if self.color and not self.p.opportunistic:
            return []
        if color in self.skipped:
            self.skipped.remove(color)
            self.remaining.append(color)
        if self.color:
            self.resume = self.resume or self.color
            self._note(t, f'veo el cubo {color} en el camino: lo llevo y después '
                          f'sigo con el {self.resume}')
        else:
            self._note(t, f'veo el cubo {color} antes que una flecha: voy por él')
        self.color = color
        self.explore_attempts = 1
        self.grasp_attempts = 0
        self.cube_hits.clear()
        return self._approach(t)

    def on_arrow(self, color: str, t: float) -> List[Effect]:
        """Flecha confirmada (filtro temporal de percepción) de ese color."""
        if color not in self.arrows_seen:
            self.arrows_seen.append(color)
        if t - self.arrow_last.get(color, -1e9) > self.p.arrow_gap:
            self.arrow_counts[color] = self.arrow_counts.get(color, 0) + 1
        self.arrow_last[color] = t
        if (self.state == EXPLORE and not self.color and color in self.remaining
                and self.eligible(color)):
            self.color = color
            self._set(EXPLORE, t, f'sigo las flechas {color} (primera vista)')
            return [self._nav(NAV_EXPLORE, t, color)]
        n_new = self.arrow_counts.get(color, 0)
        n_cur = self.arrow_counts.get(self.color, 0)
        if (self.state == EXPLORE and self.color and color != self.color
                and color in self.remaining and self.eligible(color)
                and not self.carrying and self.resume is None
                and self.p.switch_margin > 0 and n_new >= n_cur + self.p.switch_margin):
            self._note(t, f'vi {n_new} flechas {color} contra {n_cur} {self.color}: '
                          f'cambio a {color}')
            self.color = color
            self.explore_attempts = 1
            self._set(EXPLORE, t, f'sigo las flechas {color} (más vistas)')
            return [self._nav(NAV_EXPLORE, t, color)]
        return []

    def on_nav_status(self, nav_state: int, t: float, nav_color: str = '') -> List[Effect]:
        self.nav_state = nav_state
        if t <= self.cmd.t:
            return []
        if nav_state in ACTIVE_NAV:
            self.cmd.seen_active = True
            return []
        if not self._fresh_terminal(nav_state, t):
            return []

        s = self.state
        if s == EXPLORE:
            if (nav_state == TARGET_FOUND and self.color
                    and (not nav_color or nav_color == self.color)):
                self.grasp_attempts = 0
                return self._approach(t)
            if nav_state == EXPLORED_ALL:
                if self.p.persist:
                    return self._keep_looking(t, 'recorrí todo')
                self._note(t, f'recorrí todo sin ver el cubo {self.color or "(ninguno)"}: '
                              f'lo salteo')
                self._skip()
                return self._next_color(t, at_start=False)
        elif s == APPROACH:
            if nav_state == APPROACH_DONE:
                self.t_approach_done = t
                self.pick_sent = False
                if self.manual:
                    self._set(GRASP, t, f'AGARRE MANUAL: agarrá el cubo {self.color} con el '
                                        f'brazo y avisá (listo / no pude)')
                    return []
                self._set(GRASP, t, f'esperando detección del cubo {self.color}')
                return self.tick(t)
            if nav_state == APPROACH_FAILED:
                return self._approach_failed(t)
        elif s in (DELIVER, RETURN):
            if nav_state == AT_START:
                if s == DELIVER:
                    self.deposit_attempts = 0
                    if self.p.deposit_approach:
                        self.dep_phase = 'approach'
                        self._set(DEPOSIT, t, f'me acerco al canasto {self.color}')
                        return [self._nav(NAV_DEPOSIT, t, self.color)]
                    self.dep_phase = None
                    if self.manual:
                        self._set(DEPOSIT, t, f'DEPÓSITO MANUAL: dejá el cubo {self.color} en '
                                              f'su canasto y avisá (listo)')
                        return [Effect('nav', NAV_HOLD)]
                    self._set(DEPOSIT, t, f'dejando el cubo {self.color}')
                    self.action_busy = True
                    return [Effect('place', color=self.color)]
                self._set(DONE, t, self._summary())
                return [Effect('nav', NAV_HOLD)]
            if nav_state == NO_ROUTE:
                self._set(ERROR, t, 'navegación no conoce un camino al inicio')
                return [Effect('nav', NAV_HOLD)]
        elif s == DEPOSIT:
            if self.dep_phase == 'approach' and nav_state in (APPROACH_DONE, APPROACH_FAILED):
                if nav_state == APPROACH_FAILED:
                    self._note(t, f'no llegué al canasto {self.color}: lo dejo desde acá')
                return self._dep_place(t)
            if self.dep_phase == 'back' and nav_state in (AT_START, NO_ROUTE):
                self.dep_phase = None
                return self._next_color(t)
        return []

    def _dep_place(self, t: float) -> List[Effect]:
        """Frente al canasto: deja el cubo (el operador en modo manual)."""
        self.dep_phase = 'place'
        if self.manual:
            self._set(DEPOSIT, t, f'DEPÓSITO MANUAL: dejá el cubo {self.color} en '
                                  f'su canasto y avisá (listo)')
            return []
        self._set(DEPOSIT, t, f'dejando el cubo {self.color}')
        self.action_busy = True
        return [Effect('place', color=self.color)]

    def _last_colors(self):
        return {c.strip().lower() for c in self.p.last.split(',') if c.strip()}

    def eligible(self, color: str) -> bool:
        """Pendiente y no reservado para el final (o ya no queda otro)."""
        if color not in self.remaining and color not in self.skipped:
            return False
        last = self._last_colors()
        return color not in last or all(c in last for c in self.remaining)

    def pending_colors(self) -> List[str]:
        """Colores que se pueden buscar ahora (lo que sigue la navegación)."""
        out = self.remaining + [c for c in self.skipped if c not in self.remaining]
        return [c for c in out if self.eligible(c)]

    @property
    def manual(self) -> bool:
        return self.p.arm_mode == 'manual'

    def waiting_operator(self) -> bool:
        """El robot está quieto esperando que el operador mueva el brazo."""
        # yendo al canasto o volviendo de él el robot se mueve: no espera al operador
        return (self.manual and self.state in (GRASP, DEPOSIT)
                and self.dep_phase not in ('approach', 'back'))

    def on_manual(self, ok: bool, t: float) -> List[Effect]:
        """
        El operador terminó con el brazo (modo manual).

        En GRASP: ok = tiene el cubo (lo lleva al inicio); no = no pudo (otro
        acercamiento o saltea el color, como un agarre automático fallido).
        En DEPOSIT: ok = lo dejó; no = no pudo dejarlo (se cuenta igual como
        entregado: el cubo ya está en el inicio) y sigue con el próximo color.
        """
        if not self.waiting_operator():
            return []
        if self.state == GRASP:
            return self.on_action_done(ok, 'el operador no pudo agarrarlo', t)
        if not ok:
            self._note(t, f'el operador no pudo dejar el cubo {self.color} (sigo igual)')
        self.deposit_attempts = self.p.deposit_retries      # sin reintento automático
        return self.on_action_done(True, 'dejado por el operador', t)

    def on_action_done(self, ok: bool, msg: str, t: float) -> List[Effect]:
        self.action_busy = False
        if self.state == GRASP:
            if ok:
                self.carrying = True
                self._set(DELIVER, t, f'llevando el cubo {self.color} al inicio')
                return [self._nav(NAV_RETURN, t)]
            self._note(t, f'agarre fallido: {msg}')
            return self._grasp_failed(t)
        if self.state == DEPOSIT:
            if not ok and self.deposit_attempts < self.p.deposit_retries:
                self.deposit_attempts += 1
                self.action_busy = True
                self._note(t, f'depósito falló ({msg}): reintento con la postura fija')
                return [Effect('place', color=self.color, fallback=True)]
            if not ok:
                self._note(t, f'depósito informó falla: {msg} (sigo igual)')
            self.carrying = False
            self.delivered.append(self.color)
            if self.color in self.remaining:
                self.remaining.remove(self.color)
            if self.dep_phase == 'place':
                # se había acercado al canasto: vuelve marcha atrás al inicio para que el
                # próximo viaje salga de donde salía siempre
                self.dep_phase = 'back'
                self._set(DEPOSIT, t, f'cubo {self.color} dejado: vuelvo al inicio')
                return [self._nav(NAV_RETURN, t)]
            return self._next_color(t)
        return []

    def tick(self, t: float) -> List[Effect]:
        s = self.state
        if s in (IDLE, DONE, ERROR):
            return []
        # tiempo total: si no estoy llevando un cubo, volver y terminar
        if (self.p.time_limit > 0 and self.t_start is not None and not self.carrying
                and s in (EXPLORE, APPROACH, GRASP)
                and t - self.t_start > self.p.time_limit - self.p.return_margin):
            eff = [Effect('cancel_action')] if self.action_busy else []
            self.action_busy = False
            self._set(RETURN, t, 'se acaba el tiempo: vuelvo al inicio')
            return eff + [self._nav(NAV_RETURN, t)]

        if self.waiting_operator():
            # el operador tiene el tiempo que necesite (o manual_timeout)
            if self.p.manual_timeout > 0 and t - self.t_state > self.p.manual_timeout:
                self._note(t, 'el operador no avisó a tiempo')
                return self.on_manual(self.state == DEPOSIT, t)
            return []

        if s == GRASP and not self.pick_sent and not self.p.grasp_need_cube:
            if t - self.t_approach_done >= self.p.grasp_settle:
                self.pick_sent = True
                self.action_busy = True
                self.detail = f'agarrando el cubo {self.color}'
                return [Effect('pick', color=self.color)]
            return []

        if s == GRASP and not self.pick_sent:
            seen = self.cube_seen.get(self.color)
            ready = t - self.t_approach_done >= self.p.grasp_settle
            if ready and seen is not None and seen >= self.t_approach_done + self.p.grasp_settle \
                    and t - seen <= self.p.cube_fresh:
                self.pick_sent = True
                self.action_busy = True
                self.detail = f'agarrando el cubo {self.color}'
                return [Effect('pick', color=self.color)]
            if t - self.t_approach_done > self.p.grasp_settle + self.p.grasp_wait:
                self._note(t, f'no veo el cubo {self.color} después de acercarme')
                return self._grasp_failed(t)
            return []

        if s == EXPLORE:
            eff = self._check_stale(t)
            if eff:
                return eff

        timeout = {EXPLORE: self.p.explore_timeout, APPROACH: self.p.approach_timeout,
                   GRASP: self.p.grasp_timeout, DELIVER: self.p.deliver_timeout,
                   RETURN: self.p.deliver_timeout, DEPOSIT: self.p.deposit_timeout}.get(s, 0)
        if timeout and t - self.t_state > timeout:
            return self._on_timeout(t)
        return []

    # ================= transiciones =================
    def _next_color(self, t: float, at_start: bool = True) -> List[Effect]:
        """
        Elige el próximo objetivo (o termina).

        at_start: el robot está en la zona de inicio (después de depositar). Si no
        (cubo salteado a mitad del laberinto), el próximo EXPLORE sale de donde
        está, sin reset_pose: navigation conserva el mapa y la pose.
        """
        if not self.remaining and self.skipped and self.p.retry_skipped \
                and not self.retried_skipped:
            self.retried_skipped = True
            self.remaining = [c for c in self.p.order if c in self.skipped]
            self.skipped = []
            self._note(t, f'reintento los colores salteados: {self.remaining}')
        if not self.remaining:
            self._set(RETURN, t, 'terminé los cubos: vuelvo al inicio')
            return [self._nav(NAV_RETURN, t)]
        if self.resume in self.remaining:
            target = self.resume                      # el color que había fijado antes
        elif (self.p.strategy == 'fixed' or len(self.remaining) == 1
              or self.retried_skipped):
            target = next((c for c in self.remaining if self.eligible(c)), self.remaining[0])
        else:
            # el primer color pendiente cuya flecha ya se vio; si ninguno, sin fijar
            target = next((c for c in self.arrows_seen
                           if c in self.remaining and self.eligible(c)), '')
        self.resume = None
        self.color = target
        self.explore_attempts = 1
        self.cube_hits.clear()
        return self._explore(t, new_trip=at_start)

    def _skip(self):
        """Saltea el objetivo actual; sin color fijado, saltea todos los pendientes."""
        if self.color:
            if self.color in self.remaining:
                self.remaining.remove(self.color)
            self.skipped.append(self.color)
        else:
            self.skipped += self.remaining
            self.remaining = []

    def _explore(self, t: float, new_trip: bool) -> List[Effect]:
        self._set(EXPLORE, t, f'buscando el cubo {self.color}' if self.color
                  else 'explorando: sigo la primera flecha o cubo que vea')
        reset_map = self.first_explore
        # reset_pose solo al salir del inicio (viajes 2 y 3), no en un reintento a mitad
        reset_pose = new_trip and not self.first_explore
        self.first_explore = False
        return [self._nav(NAV_EXPLORE, t, self.color, reset_map, reset_pose)]

    def _approach(self, t: float) -> List[Effect]:
        self.grasp_attempts += 1
        self._set(APPROACH, t, f'acercándome al cubo {self.color} '
                               f'(intento {self.grasp_attempts})')
        return [self._nav(NAV_APPROACH, t, self.color)]

    def _check_stale(self, t: float) -> List[Effect]:
        """Rastro perdido: el color fijado no muestra flechas hace arrow_stale s."""
        if self.color != self._color_seen:          # cambió sin pasar por _set
            self._color_seen, self.color_since = self.color, t
        if (self.p.arrow_stale <= 0 or self.p.strategy != 'first_arrow' or not self.color
                or self.carrying or self.resume is not None):
            return []
        last = max(self.arrow_last.get(self.color, -1e9), self.color_since)
        if t - last <= self.p.arrow_stale:
            return []
        old = self.color
        # otro color pendiente con una flecha vista después de la última del fijado
        others = [(self.arrow_last[c], c) for c in self.remaining
                  if c != old and self.eligible(c) and self.arrow_last.get(c, -1e9) > last]
        if others:
            self.color = max(others)[1]
            self._note(t, f'sin flechas {old} hace {t - last:.0f} s: sigo las flechas '
                          f'{self.color} (vistas después)')
        else:
            self.color = ''
            self._note(t, f'sin flechas {old} hace {t - last:.0f} s: sigo la próxima flecha '
                          f'o cubo que vea, de cualquier color')
        self.explore_attempts = 1
        self._color_seen, self.color_since = self.color, t
        self._set(EXPLORE, t, f'sigo las flechas {self.color}' if self.color
                  else 'perdí el rastro: sigo la primera flecha o cubo que vea')
        return [self._nav(NAV_EXPLORE, t, self.color)]

    def _keep_looking(self, t: float, why: str) -> List[Effect]:
        """persist: otra vuelta de exploración con el mismo objetivo (no se saltea)."""
        self.explore_attempts += 1
        self.grasp_attempts = 0
        self._note(t, f'{why} sin el cubo {self.color or "(sin color: busco una flecha)"}: '
                      f'sigo buscando (vuelta {self.explore_attempts})')
        return self._explore(t, new_trip=False)

    def _approach_failed(self, t: float) -> List[Effect]:
        if self.p.persist:
            return self._keep_looking(t, 'perdí el cubo')
        if self.explore_attempts < self.p.max_explore_attempts:
            self.explore_attempts += 1
            self._note(t, f'perdí el cubo {self.color}: lo vuelvo a buscar')
            return self._explore(t, new_trip=False)
        self._note(t, f'perdí el cubo {self.color} {self.explore_attempts} veces: lo salteo')
        self._skip()
        return self._back_and_next(t)

    def _grasp_failed(self, t: float) -> List[Effect]:
        if self.grasp_attempts < self.p.max_grasp_attempts:
            return self._approach(t)
        if self.p.persist:
            return self._keep_looking(t, 'no pude agarrarlo')
        self._note(t, f'no pude agarrar el cubo {self.color}: lo salteo')
        self._skip()
        return self._back_and_next(t)

    def _back_and_next(self, t: float) -> List[Effect]:
        return self._next_color(t, at_start=False)

    def _on_timeout(self, t: float) -> List[Effect]:
        s = self.state
        name = STATE_NAMES[s]
        self._note(t, f'timeout en {name}')
        if s == EXPLORE:
            if self.p.persist:
                return self._keep_looking(t, 'timeout de exploración')
            self._skip()
            return self._next_color(t, at_start=False)
        if s == APPROACH:
            return self._approach_failed(t)
        if s == GRASP:
            eff = [Effect('cancel_action')] if self.action_busy else []
            self.action_busy = False
            return eff + self._grasp_failed(t)
        if s == DEPOSIT:
            if self.dep_phase == 'approach':            # no llegó: lo deja desde ahí
                return [Effect('nav', NAV_HOLD)] + self._dep_place(t)
            if self.dep_phase == 'back':
                self.dep_phase = None
                return self._next_color(t)
            self.action_busy = False
            return [Effect('cancel_action')] + self.on_action_done(False, 'timeout', t)
        self._set(ERROR, t, f'timeout en {name}: no llego al inicio')
        return [Effect('nav', NAV_HOLD)]

    # ================= utilidades =================
    def _nav(self, mode: int, t: float, color: str = '', reset_map: bool = False,
             reset_pose: bool = False) -> Effect:
        self.cmd = _Cmd(t=t, pre_state=self.nav_state, seen_active=False)
        return Effect('nav', mode, color, reset_map, reset_pose)

    def _fresh_terminal(self, nav_state: int, t: float) -> bool:
        c = self.cmd
        return (c.seen_active or nav_state != c.pre_state
                or t - c.t > self.p.stale_grace)

    def _set(self, state: int, t: float, detail: str):
        self.state, self.t_state, self.detail = state, t, detail
        if self.color != self._color_seen:          # desde cuándo sigue este color
            self._color_seen, self.color_since = self.color, t
        self._note(t, f'{STATE_NAMES[state]}: {detail}')

    def _note(self, t: float, text: str):
        self.log.append((t, text))

    def _summary(self) -> str:
        s = f'entregados: {self.delivered or "ninguno"}'
        if self.skipped:
            s += f'; sin entregar: {self.skipped}'
        return s
