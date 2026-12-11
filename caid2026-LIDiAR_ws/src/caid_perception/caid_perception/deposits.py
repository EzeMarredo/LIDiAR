"""
Detector de depósitos (versión por color).

Todavía no sabemos cómo se identifican los depósitos (color, número o ambos):
está en las preguntas a la organización. Esta versión supone una zona GRANDE
del color del cubo. Lo que la distingue de un cubo o una flecha del mismo
color es el tamaño: se exige un área mínima mucho mayor.

Si resultan estar numerados, se agrega un segundo detector (template matching
de "1", "2", "3") con la misma salida y se elige por parámetro 'deposit.mode'.
"""

from dataclasses import dataclass
from typing import List, Optional

from caid_perception.colors import clean_mask, COLOR_BLUE, COLOR_GREEN, COLOR_RED, ColorClass
from caid_perception.ground_projection import GroundProjector
import cv2
import numpy as np

# rojo -> 1, verde -> 2, azul -> 3 (página oficial de CAID 2026)
DEPOSIT_ID = {COLOR_RED: 1, COLOR_GREEN: 2, COLOR_BLUE: 3}


@dataclass
class DepositParams:
    min_area_px: int = 4000
    min_solidity: float = 0.6
    open_px: int = 5
    close_px: int = 9


@dataclass
class DepositCandidate:
    color: str
    color_id: int
    deposit_id: int
    u: int
    v: int
    w: int
    h: int
    area: float
    confidence: float
    position: Optional[np.ndarray] = None


def detect_deposits(hsv: np.ndarray, colors: List[ColorClass], p: DepositParams,
                    projector: Optional[GroundProjector] = None) -> List[DepositCandidate]:
    out = []
    for cc in colors:
        mask = clean_mask(cc.mask(hsv), p.open_px, p.close_px)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < p.min_area_px:
                continue
            hull_area = cv2.contourArea(cv2.convexHull(cnt))
            solidity = area / hull_area if hull_area > 0 else 0.0
            if solidity < p.min_solidity:
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            pos = None
            if projector is not None:
                # punto del piso bajo el centro inferior de la zona
                pos = projector.project(x + w / 2.0, float(y + h), 0.0)
            conf = float(np.clip(solidity, 0, 1))
            out.append(DepositCandidate(cc.name, cc.color_id, DEPOSIT_ID.get(cc.color_id, 0),
                                        x, y, w, h, area, conf, pos))
    out.sort(key=lambda d: -d.area)
    return out


def detect_strip_deposits(hsv: np.ndarray, colors: List[ColorClass],
                          projector: Optional[GroundProjector] = None,
                          min_area_px: int = 600, min_overlap: float = 0.5,
                          max_gap: float = 0.5, min_aspect: float = 1.2,
                          exclude=(),
                          ) -> List[DepositCandidate]:
    """
    Canasto por color, sin YOLO: la tira de dos o tres colores uno al lado del otro.

    Respaldo para cuando YOLO no ve el canasto (en el piso, visto desde el robot, 4/12).
    Un cubo o una flecha son de un solo color; la tira son manchas de colores
    distintos, a la misma altura (se pisan al menos min_overlap en vertical), pegadas
    (separadas menos de max_gap de la más angosta) y más anchas que altas en conjunto.
    Cada mancha de la tira es un depósito. exclude: recuadros (u, v, w, h) de flechas y
    cubos ya detectados; una mancha que cae casi entera adentro de uno no cuenta (dos
    flechas de colores distintos una al lado de la otra no son un canasto).
    """
    def inside(x, y, w, h):
        for u, v, bw, bh in exclude:
            ix = max(0, min(x + w, u + bw) - max(x, u))
            iy = max(0, min(y + h, v + bh) - max(y, v))
            if ix * iy > 0.5 * w * h:
                return True
        return False

    blobs = []
    for cc in colors:
        mask = clean_mask(cc.mask(hsv), 3, 7)
        n, _, st, _ = cv2.connectedComponentsWithStats(mask)
        for i in range(1, n):
            x, y, w, h, a = (int(t) for t in st[i])
            if a >= min_area_px and not inside(x, y, w, h):
                blobs.append((cc, x, y, w, h, a))
    if len(blobs) < 2:
        return []

    def near(b1, b2):
        if b1[0].name == b2[0].name:
            return False
        top, bot = max(b1[2], b2[2]), min(b1[2] + b1[4], b2[2] + b2[4])
        if bot - top < min_overlap * min(b1[4], b2[4]):
            return False
        gap = max(b1[1], b2[1]) - min(b1[1] + b1[3], b2[1] + b2[3])
        return gap <= max_gap * min(b1[3], b2[3])

    # grupos de manchas vecinas (unión simple)
    group = list(range(len(blobs)))

    def root(i):
        while group[i] != i:
            i = group[i]
        return i
    for i in range(len(blobs)):
        for j in range(i + 1, len(blobs)):
            if near(blobs[i], blobs[j]):
                group[root(i)] = root(j)
    out = []
    for g in {root(i) for i in range(len(blobs))}:
        members = [b for i, b in enumerate(blobs) if root(i) == g]
        if len({b[0].name for b in members}) < 2:
            continue
        x0 = min(b[1] for b in members)
        x1 = max(b[1] + b[3] for b in members)
        y0 = min(b[2] for b in members)
        y1 = max(b[2] + b[4] for b in members)
        if x1 - x0 < min_aspect * (y1 - y0):
            continue
        for cc, x, y, w, h, a in members:
            pos = None
            if projector is not None:
                pos = projector.project(x + w / 2.0, float(y + h), 0.0)
            out.append(DepositCandidate(cc.name, cc.color_id, DEPOSIT_ID.get(cc.color_id, 0),
                                        x, y, w, h, float(a), 0.5, pos))
    out.sort(key=lambda d: -d.area)
    return out


def complete_strip(deps: List[DepositCandidate], colors: List[ColorClass],
                   projector: Optional[GroundProjector] = None,
                   order=('blue', 'green', 'red'), img_w: Optional[int] = None,
                   conf_scale: float = 0.5) -> List[DepositCandidate]:
    """
    Agrega la zona del canasto que falta cuando se ven las otras dos.

    El canasto es una tira de tres zonas iguales en orden fijo (azul | verde | rojo,
    11.3 cm cada una). La cámara del robot ve el azul marino casi gris (10/12: S 29,
    el umbral pide 120): YOLO y el color encuentran verde y rojo, el azul no. Con dos
    zonas a la vista la tercera sale de la geometría, sin mirar su color:
      - falta una punta: está del lado de la del medio opuesto a la otra punta, a la
        misma distancia (vale de frente o desde atrás: se usa el orden relativo);
      - falta la del medio: a mitad de camino entre las puntas.
    Se completa solo si hay exactamente una zona de cada uno de esos dos colores (con
    dos canastos o zonas repetidas no se sabe cuál va con cuál) y si están a la
    distancia de una tira (centros a 0.6-1.6 anchos si son vecinas, 1.5-3 si son las
    puntas). Confianza: conf_scale por la menor de las dos.
    """
    if len(order) != 3:
        return deps
    named = {}
    for d in deps:
        if not d.color:
            continue
        if d.color in named:
            return deps                      # repetida: ambiguo
        named[d.color] = d
    missing = [c for c in order if c not in named]
    if len(missing) != 1 or len(named) != 2 or set(named) - set(order):
        return deps
    by_name = {cc.name: cc for cc in colors}
    m = order.index(missing[0])
    if m == 1:
        a, b = named[order[0]], named[order[2]]
    else:
        a, b = named[order[1]], named[order[2 - m]]     # a: la del medio, b: la otra punta
    ca, cb = a.u + a.w / 2.0, b.u + b.w / 2.0
    zw = (a.w + b.w) / 2.0
    dist = abs(ca - cb) / max(zw, 1.0)
    if m == 1:
        if not 1.5 <= dist <= 3.0:
            return deps
        cu = (ca + cb) / 2.0
    else:
        if not 0.6 <= dist <= 1.6:
            return deps
        cu = 2.0 * ca - cb
    v = int(round((a.v + b.v) / 2.0))
    h = int(round((a.h + b.h) / 2.0))
    w = int(round(zw))
    u = int(round(cu - zw / 2.0))
    if img_w is not None and (cu < 0 or cu >= img_w):
        return deps                          # su centro quedaría fuera de la imagen
    pos = None
    if a.position is not None and b.position is not None:
        pa, pb = np.asarray(a.position, float), np.asarray(b.position, float)
        pos = (pa + pb) / 2.0 if m == 1 else 2.0 * pa - pb
    elif projector is not None:
        pos = projector.project(cu, float(v + h), 0.0)
    cc = by_name.get(missing[0])
    cid = cc.color_id if cc is not None else 0
    new = DepositCandidate(missing[0], cid, DEPOSIT_ID.get(cid, 0), u, v, w, h,
                           float(w * h), conf_scale * min(a.confidence, b.confidence), pos)
    return list(deps) + [new]


def _strip_groups(deps: List[DepositCandidate], min_overlap: float = 0.5,
                  max_gap: float = 0.6) -> List[List[DepositCandidate]]:
    """Zonas vecinas (a la misma altura y pegadas) agrupadas en tiras."""
    def near(a, b):
        top, bot = max(a.v, b.v), min(a.v + a.h, b.v + b.h)
        if bot - top < min_overlap * min(a.h, b.h):
            return False
        gap = max(a.u, b.u) - min(a.u + a.w, b.u + b.w)
        return gap <= max_gap * min(a.w, b.w)
    group = list(range(len(deps)))

    def root(i):
        while group[i] != i:
            i = group[i]
        return i
    for i in range(len(deps)):
        for j in range(i + 1, len(deps)):
            if near(deps[i], deps[j]):
                group[root(i)] = root(j)
    out = {}
    for i, d in enumerate(deps):
        out.setdefault(root(i), []).append(d)
    return list(out.values())


def one_basket(deps: List[DepositCandidate]) -> List[DepositCandidate]:
    """
    En la pista hay UN canasto: se queda con una sola tira de zonas.

    Con el piso brillante aparecía el reflejo (otra tira más abajo, en la imagen) o un
    segundo recuadro de YOLO sin color ("CANASTO ?" en el panel, 10/12), y con un color
    repetido complete_strip no podía calcular la zona que falta. Gana la tira con más
    colores distintos; empatadas, la de más arriba en la imagen (el reflejo cae abajo);
    después, la de más confianza. Los recuadros sin color se descartan si hay zonas
    con color; si no hay ninguna, queda el de más confianza (el canasto entero).
    """
    zones = [d for d in deps if d.color]
    if not zones:
        return [max(deps, key=lambda d: d.confidence)] if deps else []
    best = max(_strip_groups(zones),
               key=lambda g: (len({d.color for d in g}),
                              -sum(d.v + d.h / 2.0 for d in g) / len(g),
                              sum(d.confidence for d in g)))
    keep = {}
    for d in best:                       # una zona por color (la de más confianza)
        if d.color not in keep or d.confidence > keep[d.color].confidence:
            keep[d.color] = d
    return sorted(keep.values(), key=lambda d: d.u)


def whole_basket(deps: List[DepositCandidate],
                 projector: Optional[GroundProjector] = None) -> List[DepositCandidate]:
    """
    Agrega el canasto ENTERO (color '', deposit_id 0) a las zonas de color.

    Recuadro que abarca las zonas; posición: el promedio de las de las zonas (el
    centro del canasto, 34 x 9.4 cm) o, si no hay, el piso bajo el centro del recuadro.
    Si ya está solo el entero (sin zonas), se deja como está.
    """
    zones = [d for d in deps if d.color]
    if not zones:
        return deps
    u0 = min(d.u for d in zones)
    v0 = min(d.v for d in zones)
    u1 = max(d.u + d.w for d in zones)
    v1 = max(d.v + d.h for d in zones)
    pts = [np.asarray(d.position, float) for d in zones if d.position is not None]
    pos = None
    if pts:
        pos = np.mean(pts, axis=0)
    elif projector is not None:
        pos = projector.project((u0 + u1) / 2.0, float(v1), 0.0)
    whole = DepositCandidate('', 0, 0, u0, v0, u1 - u0, v1 - v0, float((u1 - u0) * (v1 - v0)),
                             max(d.confidence for d in zones), pos)
    return [d for d in deps if d.color] + [whole]
