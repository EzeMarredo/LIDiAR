"""
Mapa topológico del laberinto, construido en vivo.

Nodo  = lugar donde el robot tiene que decidir o girar: intersección, curva,
        callejón sin salida, la zona de inicio.
Arista = pasillo recto entre dos nodos, con su largo medido por encoders.

Rumbos absolutos cuantizados (el laberinto es ortogonal):
    0 = +x del odom (hacia donde miraba el robot al arrancar)
    1 = +y (izquierda del arranque),  2 = -x,  3 = -y

Por qué cuantizar: el rumbo por encoders en skid-steer deriva con cada giro.
Si después de cada giro se redondea al múltiplo de 90 grados más cercano,
el error se anula siempre que un giro individual erre menos de 45 grados.
La posición de cada nodo se integra "sobre la grilla":
    pos_nuevo = pos_anterior + distancia * versor(rumbo cuantizado)
así el error de rumbo no se convierte en error lateral de posición.

Sin ROS: lo usa navigation_node y se testea con un laberinto simulado.
"""

from dataclasses import dataclass, field
import heapq
import math
from typing import Dict, List, Optional, Tuple

# Direcciones relativas (mismos valores que ArrowDetection / DecideJunction)
FORWARD, LEFT, RIGHT, BACK = 0, 1, 2, 3
REL_OFFSET = {FORWARD: 0, LEFT: 1, RIGHT: 3, BACK: 2}
UNIT = {0: (1.0, 0.0), 1: (0.0, 1.0), 2: (-1.0, 0.0), 3: (0.0, -1.0)}


def quantize_heading(yaw: float) -> Tuple[int, float]:
    """Rumbo continuo (rad) -> (índice 0..3, error en rad respecto del eje)."""
    k = int(round(yaw / (math.pi / 2.0)))
    err = yaw - k * math.pi / 2.0
    return k % 4, err


def rel_to_abs(heading: int, rel: int) -> int:
    return (heading + REL_OFFSET[rel]) % 4


def abs_to_rel(heading: int, absdir: int) -> int:
    off = (absdir - heading) % 4
    return {0: FORWARD, 1: LEFT, 3: RIGHT, 2: BACK}[off]


@dataclass
class Exit:
    edge: Optional[int] = None       # None = salida vista pero no recorrida
    traversals: int = 0              # marcas de Trémaux


@dataclass
class ArrowHint:
    absdir: int
    length_class: int
    confidence: float


@dataclass
class Node:
    node_id: int
    x: float
    y: float
    exits: Dict[int, Exit] = field(default_factory=dict)        # rumbo abs -> salida
    hints: Dict[int, ArrowHint] = field(default_factory=dict)   # color -> pista
    visits: int = 0

    def unexplored(self) -> List[int]:
        return [d for d, e in self.exits.items() if e.edge is None]


@dataclass
class Edge:
    edge_id: int
    a: int
    dir_a: int        # salida de 'a' por la que se entra al pasillo
    b: int
    dir_b: int        # salida de 'b'
    length: float

    def other(self, n: int) -> Tuple[int, int]:
        """(nodo del otro extremo, salida por la que se llega a él)."""
        return (self.b, self.dir_b) if n == self.a else (self.a, self.dir_a)


class TopoMap:

    def __init__(self, assoc_gate: float = 0.20):
        self.home: Optional[int] = None      # la zona de inicio: se asocia solo por posición
        self.nodes: Dict[int, Node] = {}
        self.edges: Dict[int, Edge] = {}
        self.assoc_gate = assoc_gate
        self._nid = 0
        self._eid = 0

    # ---------------------------------------------------------------- nodos
    def add_node(self, x: float, y: float, open_abs: List[int]) -> Node:
        n = Node(self._nid, x, y, {d: Exit() for d in open_abs})
        self.nodes[n.node_id] = n
        self._nid += 1
        return n

    def find_node(self, x: float, y: float, arrival_exit: int,
                  open_abs: List[int], gate: Optional[float] = None) -> Optional[Node]:
        """
        Asociación de datos: decide si este lugar ya está en el mapa.

        Candidato = nodo dentro de 'assoc_gate' metros de la posición estimada
        que tenga una salida en la dirección por la que llegamos y cuyas
        salidas coincidan con las paredes que vemos ahora.
        """
        best, best_d = None, self.assoc_gate if gate is None else gate
        for n in self.nodes.values():
            d = math.hypot(n.x - x, n.y - y)
            if d > best_d:
                continue
            if arrival_exit not in n.exits:
                continue
            # la zona de inicio suele ser un área abierta: ahí los ultrasónicos
            # no ven las mismas "salidas" que al arrancar
            if n.node_id != self.home and set(n.exits) != set(open_abs):
                continue
            best, best_d = n, d
        return best

    # ---------------------------------------------------------------- aristas
    def connect(self, a: int, dir_a: int, b: int, dir_b: int, length: float) -> Edge:
        """Crea (o reusa) la arista y suma una pasada (marca de Trémaux)."""
        ea = self.nodes[a].exits.setdefault(dir_a, Exit())
        eb = self.nodes[b].exits.setdefault(dir_b, Exit())
        if ea.edge is not None:
            edge = self.edges[ea.edge]
        else:
            edge = Edge(self._eid, a, dir_a, b, dir_b, length)
            self.edges[edge.edge_id] = edge
            self._eid += 1
            ea.edge = eb.edge = edge.edge_id
        ea.traversals += 1
        if eb is not ea:
            eb.traversals += 1
        return edge

    # ---------------------------------------------------------------- caminos
    def dijkstra(self, start: int) -> Tuple[Dict[int, float], Dict[int, Tuple[int, int]]]:
        """Calcula distancias desde 'start' y, por nodo, (nodo previo, salida tomada)."""
        dist = {start: 0.0}
        prev: Dict[int, Tuple[int, int]] = {}
        pq = [(0.0, start)]
        while pq:
            d, u = heapq.heappop(pq)
            if d > dist.get(u, math.inf):
                continue
            for out_dir, ex in self.nodes[u].exits.items():
                if ex.edge is None:
                    continue
                v, _ = self.edges[ex.edge].other(u)
                nd = d + self.edges[ex.edge].length
                if nd < dist.get(v, math.inf):
                    dist[v] = nd
                    prev[v] = (u, out_dir)
                    heapq.heappush(pq, (nd, v))
        return dist, prev

    def first_step(self, start: int, goal: int) -> Optional[int]:
        """Salida absoluta a tomar en 'start' para ir por el camino más corto a 'goal'."""
        if start == goal:
            return None
        _, prev = self.dijkstra(start)
        if goal not in prev:
            return None
        node = goal
        while prev[node][0] != start:
            node = prev[node][0]
        return prev[node][1]

    def path_length(self, start: int, goal: int) -> float:
        dist, _ = self.dijkstra(start)
        return dist.get(goal, math.inf)
