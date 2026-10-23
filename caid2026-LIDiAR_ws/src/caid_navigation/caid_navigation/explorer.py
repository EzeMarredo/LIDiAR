"""
Decisión en cada intersección: exploración tipo Trémaux + flechas + Dijkstra.

Contrato con la capa reactiva (centrado en pasillo, giros):
    la capa reactiva avanza por el pasillo; cuando llega al CENTRO de una
    intersección, curva o callejón, llama a on_junction() con su pose de
    odometría, qué lados están abiertos y cuánto recorrió desde el nodo
    anterior. Recibe la dirección relativa a tomar, gira y sigue.

Política de decisión, en orden:
    1. Modo 'goto' (llevar un cubo, volver al inicio): primer paso del camino
       más corto (Dijkstra) hacia el nodo destino.
    2. Flecha del color objetivo registrada en este nodo -> esa salida.
    3. Salida sin explorar -> se prefiere seguir derecho (no gira = rápido),
       después izquierda, después derecha.
    4. Sin salidas nuevas -> ir por Dijkstra al nodo más cercano que tenga
       salidas sin explorar ("frontera").
    5. No quedan fronteras -> el laberinto está completamente explorado: STOP.

Relación con Trémaux: Trémaux (marcar cada pasillo al recorrerlo, nunca más
de dos veces) es una búsqueda en profundidad que funciona sin mapa. Acá sí
hay mapa, así que en vez de deshacer el camino pasillo por pasillo se salta
directo a la frontera más cercana. Sigue siendo completo (el grafo es finito
y cada decisión explora una salida nueva o se acerca a una) y nunca queda
dando vueltas alrededor de una isla, porque el criterio es "salida no
explorada", no "seguir una pared".
"""

from dataclasses import dataclass, field
import math
from typing import List, Optional, Tuple

from caid_navigation.topo_map import (abs_to_rel, ArrowHint, BACK, FORWARD, LEFT,
                                      quantize_heading, rel_to_abs, RIGHT, TopoMap, UNIT)

STOP = 254
PREFERENCE = (FORWARD, LEFT, RIGHT)


@dataclass
class Decision:
    action: int                 # FORWARD / LEFT / RIGHT / BACK / STOP
    expected_segments: int = 0
    reason: str = ''
    node_id: int = -1


@dataclass
class PendingArrow:
    color_id: int
    absdir: int
    length_class: int
    confidence: float


@dataclass
class Explorer:
    tmap: TopoMap = field(default_factory=TopoMap)
    goal_color: Optional[int] = None        # color cuyas flechas seguir
    goto_node: Optional[int] = None         # destino en modo 'goto'
    min_arrow_conf: float = 0.5

    current: Optional[int] = None           # nodo donde está / del que salió
    leaving_dir: Optional[int] = None       # salida absoluta tomada en 'current'
    x: float = 0.0                          # posición estimada sobre la grilla
    y: float = 0.0
    pending_arrows: List[PendingArrow] = field(default_factory=list)
    home: Optional[int] = None

    # ------------------------------------------------------------ arranque
    def start(self, yaw: float = 0.0) -> int:
        """Crea el nodo de la zona de inicio. El robot sale hacia adelante."""
        h, _ = quantize_heading(yaw)
        n = self.tmap.add_node(0.0, 0.0, [h])
        n.visits = 1
        self.current, self.leaving_dir = n.node_id, h
        self.home = self.tmap.home = n.node_id
        return n.node_id

    # ------------------------------------------------------------ flechas
    def on_arrow(self, color_id: int, rel_dir: int, length_class: int,
                 confidence: float, yaw: float):
        """
        Una flecha confirmada por percepción mientras se recorre un pasillo.

        Se guarda con dirección ABSOLUTA (con el rumbo del momento) y se asocia
        a la próxima intersección: las flechas indican qué hacer al llegar.
        """
        if confidence < self.min_arrow_conf or rel_dir not in (FORWARD, LEFT, RIGHT, BACK):
            return
        h, _ = quantize_heading(yaw)
        new = PendingArrow(color_id, rel_to_abs(h, rel_dir), length_class, confidence)
        # una pista por color: se queda la de mayor confianza
        for i, pa in enumerate(self.pending_arrows):
            if pa.color_id == color_id:
                if confidence >= pa.confidence:
                    self.pending_arrows[i] = new
                return
        self.pending_arrows.append(new)

    # ------------------------------------------------------------ intersección
    def on_junction(self, yaw: float, open_forward: bool, open_left: bool,
                    open_right: bool, dist_from_last: float) -> Decision:
        h, _ = quantize_heading(yaw)
        arrival_exit = (h + 2) % 4                       # por donde entramos
        open_abs = [arrival_exit]
        for rel, ok in ((FORWARD, open_forward), (LEFT, open_left), (RIGHT, open_right)):
            if ok:
                open_abs.append(rel_to_abs(h, rel))

        # posición estimada: integración sobre la grilla con el rumbo cuantizado
        ux, uy = UNIT[h]
        px, py = self.x + dist_from_last * ux, self.y + dist_from_last * uy

        # Ventana de asociación FIJA (~2/3 de segmento). Se probó una ventana que
        # crece con la distancia recorrida y fue peor en simulación: o arranca
        # chica y duplica nodos, o crece más que un segmento y confunde vecinos.
        node = self.tmap.find_node(px, py, arrival_exit, open_abs)
        reason = ''
        if node is None:
            node = self.tmap.add_node(px, py, open_abs)
            reason = f'nodo nuevo {node.node_id}'
        else:
            reason = f'nodo conocido {node.node_id} (cierre de lazo)'
        node.visits += 1
        # la posición del nodo es la referencia: se corrige la deriva acumulada
        self.x, self.y = node.x, node.y

        if self.current is not None and self.leaving_dir is not None:
            self.tmap.connect(self.current, self.leaving_dir, node.node_id, arrival_exit,
                              max(dist_from_last, 1e-3))

        for pa in self.pending_arrows:
            old = node.hints.get(pa.color_id)
            if old is None or pa.confidence >= old.confidence:
                node.hints[pa.color_id] = ArrowHint(pa.absdir, pa.length_class, pa.confidence)
        self.pending_arrows.clear()

        out_abs, expected, why = self._choose(node.node_id, arrival_exit)
        self.current = node.node_id
        if out_abs is None:
            self.leaving_dir = None
            return Decision(STOP, 0, f'{reason}; {why}', node.node_id)
        self.leaving_dir = out_abs
        return Decision(abs_to_rel(h, out_abs), expected, f'{reason}; {why}', node.node_id)

    # ------------------------------------------------------------ política
    def _choose(self, nid: int, arrival_exit: int) -> Tuple[Optional[int], int, str]:
        node = self.tmap.nodes[nid]
        heading_in = (arrival_exit + 2) % 4

        if self.goto_node is not None:
            if nid == self.goto_node:
                return None, 0, 'llegué al destino'
            step = self.tmap.first_step(nid, self.goto_node)
            if step is not None:
                return step, 0, f'camino más corto a {self.goto_node}'
            # destino no alcanzable con lo conocido: seguir explorando

        if self.goal_color is not None and self.goal_color in node.hints:
            hint = node.hints[self.goal_color]
            ex = node.exits.get(hint.absdir)
            if ex is not None and ex.traversals < 2:
                return hint.absdir, hint.length_class, 'flecha del color objetivo'

        fresh = node.unexplored()
        if fresh:
            for rel in PREFERENCE:
                d = rel_to_abs(heading_in, rel)
                if d in fresh:
                    return d, 0, 'salida sin explorar'
            return fresh[0], 0, 'salida sin explorar'

        target = self._nearest_frontier(nid)
        if target is None:
            return None, 0, 'laberinto explorado por completo'
        step = self.tmap.first_step(nid, target)
        return step, 0, f'volver a la frontera {target}'

    def _nearest_frontier(self, nid: int) -> Optional[int]:
        dist, _ = self.tmap.dijkstra(nid)
        best, best_d = None, math.inf
        for n_id, d in dist.items():
            if n_id != nid and self.tmap.nodes[n_id].unexplored() and d < best_d:
                best, best_d = n_id, d
        return best

    # ------------------------------------------------------------ utilidades para mission
    def nearest_node(self, x: float, y: float) -> Optional[int]:
        if not self.tmap.nodes:
            return None
        return min(self.tmap.nodes.values(),
                   key=lambda n: math.hypot(n.x - x, n.y - y)).node_id

    def go_to(self, node_id: Optional[int]):
        """Activa (o con None desactiva) el modo de ir a un nodo conocido."""
        self.goto_node = node_id

    def go_home(self):
        self.goto_node = self.home


__all__ = ['Explorer', 'Decision', 'STOP', 'FORWARD', 'LEFT', 'RIGHT', 'BACK']
