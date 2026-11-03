r"""
Detector de flechas: color + geometría invariante afín.

Geometría del reglamento final (anexo, mm): punta 70 de ancho x 50 de alto,
cuerpo 10 de ancho, largo de cuerpo L = 30 (cerca) / 60 (normal) / 100 (lejos).
El largo indica cuántos segmentos rectos siguen antes de la curva (1, 2, >= 3).
Las medidas son parámetros (arrow.head_*_mm, arrow.body_*_mm): si las flechas
impresas difieren, se cargan las reales sin tocar código.

         apex                     Puntos que se usan:
          /\\                      - d1, d2: las dos esquinas internas (defectos
         /  \\                       de convexidad), donde el cuerpo se une a la punta
   w1 __/ m  \\__ w2               - m: punto medio de d1 d2 (sobre el eje)
        d1  d2                     - apex: vértice de la punta
        |    |                     - cola: borde plano opuesto, paralelo a d1 d2
        |    |  <- cuerpo L
        |____|

Coordenadas oblicuas:  p = m + a * e + b * (apex - m),  con e = (d2 - d1) / 2
    b = 1 en el vértice, b = 0 sobre la recta d1 d2, b = -L/50 sobre la cola.

Una transformación afín (escala, rotación, escorzo de una pared vista en
diagonal) manda rectas en rectas, paralelas en paralelas y conserva cocientes
de longitudes sobre una misma recta. Por eso a y b no cambian, y tampoco:
    fracción de punta  f = 1 / (1 - b_cola) = 50 / (50 + L)
        cerca 0.625 | normal 0.455 | lejos 0.333
    ancho de alas / ancho de cuerpo = 70 / 10 = 7  (a en las alas = ±7)
    vértice centrado: a_apex = 0
Estas tres cantidades además sirven para rechazar blobs que no son flechas.
"""

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Tuple

from caid_perception.colors import clean_mask, ColorClass
import cv2
import numpy as np

# ArrowDetection.*
FORWARD, LEFT, RIGHT, BACK, UNKNOWN = 0, 1, 2, 3, 255

LENGTH_UNKNOWN = 0                     # ArrowDetection.LENGTH_UNKNOWN
HEAD_BAND = (0.08, 0.5)                # franja de la punta donde se miden las alas


@dataclass
class ArrowParams:
    min_area_px: int = 120
    max_area_px: int = 120000
    min_solidity: float = 0.40           # ideal: 0.70 (L=30), 0.57 (L=60), 0.48 (L=100)
    max_solidity: float = 0.92
    min_defect_px: float = 1.5           # profundidad mínima de las esquinas internas
    min_defect_balance: float = 0.35     # profundidad menor / mayor (las dos esquinas ~iguales)
    # alas / cuerpo medido en la franja de la punta: ~6.4 con la flecha oficial,
    # ~2.5-3 con puntas angostas. Rango amplio: la forma la decide el puntaje.
    min_wing_ratio: float = 1.5
    max_wing_ratio: float = 9.0
    max_apex_offset: float = 0.35        # descentrado de alas/cuerpo respecto del eje (ideal 0)
    min_body_px: float = 6.0             # cuerpo de 10 mm en >= 6 px: alcance ~1 m (f = 751)
    max_body_ratio: float = 1.6          # ancho de la cola / ancho del cuerpo (ideal 1)
    tail_percentile: float = 2.0         # robustez a píxeles sueltos en el borde de la cola
    open_px: int = 3
    close_px: int = 5
    # geometría (mm); solo los cocientes importan
    head_len_mm: float = 50.0
    head_width_mm: float = 70.0
    body_width_mm: float = 10.0
    body_len_mm: List[float] = field(default_factory=lambda: [30.0, 60.0, 100.0])
    # El largo indica segmentos rectos (1, 2, >= 3). Clasificar exige que el
    # largo también tenga mayoría en el filtro temporal; con False no se
    # clasifica (LENGTH_UNKNOWN = 0) y el largo no penaliza la confianza.
    use_length_class: bool = False


@dataclass
class ArrowShape:
    angle: float                 # rad, sentido cola->punta; 0 = derecha, +pi/2 = arriba
    tip_fraction: float
    length_class: int            # 1, 2, 3 (0 = sin clasificar)
    class_conf: float            # 0-1, margen respecto de la frontera entre clases
    wing_ratio: float
    apex_offset: float
    apex: Tuple[float, float]
    base_mid: Tuple[float, float]
    # Para medir la distancia (GroundProjector.from_arrow_head): vértice virtual y
    # dos puntos de los bordes de la punta a la altura head_frac (fracción del
    # camino de la base al vértice), sacados de rectas ajustadas a los bordes.
    head_apex: Tuple[float, float] = (0.0, 0.0)
    head_left: Tuple[float, float] = (0.0, 0.0)
    head_right: Tuple[float, float] = (0.0, 0.0)
    head_frac: float = 0.0
    head_ok: bool = False


@dataclass
class ArrowCandidate:
    color: str
    color_id: int
    direction: int
    shape: ArrowShape
    u: int
    v: int
    w: int
    h: int
    solidity: float
    confidence: float


def tip_fractions(p: ArrowParams) -> Dict[int, float]:
    """Fracción de punta ideal de cada clase (1, 2, 3) según la geometría."""
    return {k + 1: p.head_len_mm / (p.head_len_mm + L) for k, L in enumerate(p.body_len_mm)}


def wing_ideal(p: ArrowParams) -> float:
    """Ancho de alas esperado en la franja de medición: el máximo está en su borde inferior."""
    return p.head_width_mm / p.body_width_mm * (1.0 - HEAD_BAND[0])


def classify_fraction(f: float, p: ArrowParams) -> Tuple[int, float]:
    """
    Vecino más cercano entre las tres fracciones ideales.

    La confianza es 1 sobre el valor ideal y 0 sobre la frontera con la clase
    vecina más próxima (punto medio entre las dos fracciones).
    """
    fr = tip_fractions(p)
    k, fc = min(fr.items(), key=lambda kv: abs(kv[1] - f))
    half_gap = min(abs(fc - v) for kk, v in fr.items() if kk != k) / 2.0
    conf = float(np.clip(1.0 - abs(f - fc) / half_gap, 0.0, 1.0))
    return k, conf


def direction_from_angle(angle: float) -> int:
    """
    Sectores de 90 grados centrados en los ejes de la imagen.

    Con la inclinación máxima de ±30 grados del reglamento quedan 15 grados de
    margen a cada frontera.
    """
    a = math.degrees(angle) % 360.0
    if a < 45 or a >= 315:
        return RIGHT
    if a < 135:
        return FORWARD
    if a < 225:
        return LEFT
    return BACK


def _two_inner_corners(cnt: np.ndarray, p: ArrowParams):
    """
    Las dos esquinas internas aproximadas y el tramo de contorno de cada una.

    Devuelve ((d1, tramo1), (d2, tramo2)): d es el punto más profundo del
    defecto de convexidad y tramo, los índices del contorno entre los dos
    vértices del hull que lo encierran (lado del cuerpo + borde trasero del ala).
    """
    hull = cv2.convexHull(cnt, returnPoints=False)
    if hull is None or len(hull) < 4:
        return None
    try:
        defects = cv2.convexityDefects(cnt, hull)
    except cv2.error:
        return None
    if defects is None or len(defects) < 2:
        return None
    defects = defects.reshape(-1, 4)       # (N,1,4) en OpenCV 4.x, (N,4) en 5.x
    order = np.argsort(-defects[:, 3])
    d_a, d_b = defects[order[0]], defects[order[1]]
    depth_a, depth_b = d_a[3] / 256.0, d_b[3] / 256.0
    if depth_b < p.min_defect_px or depth_b / depth_a < p.min_defect_balance:
        return None
    pts = cnt.reshape(-1, 2)
    n = len(pts)

    def span(d):
        start, end = int(d[0]), int(d[1])
        return np.arange(start, end + 1) if end >= start else \
            np.concatenate([np.arange(start, n), np.arange(0, end + 1)])
    return ((pts[d_a[2]].astype(np.float64), span(d_a)),
            (pts[d_b[2]].astype(np.float64), span(d_b)))


def _refine_corner(pts, idx, m, u):
    """
    Ubica la esquina interna con el eje de la flecha ya estimado.

    Con cuerpos largos y finos, el lado del cuerpo es casi paralelo a la recta
    del hull (cola -> ala): la profundidad del defecto varía muy poco a lo largo
    del lado y el ruido del contorno corre el "punto más profundo" varios
    píxeles hacia la cola, distinto en cada lado. La esquina verdadera es el
    punto del tramo más avanzado hacia la punta (coordenada u) y más cerca del
    eje: maximiza u - 2 |lateral|. Sobre el lado del cuerpo crece u con lateral
    constante; sobre el borde trasero del ala u queda fijo y crece lateral. El
    peso 2 hace que en el redondeo de la esquina (a 45 grados, por el blur y el
    cierre morfológico) gane el comienzo del redondeo y no un punto cualquiera.
    """
    q = pts[idx] - m
    along = q @ u
    lateral = np.abs(q @ np.array([-u[1], u[0]]))
    return pts[idx[np.argmax(along - 2.0 * lateral)]]


def _hypothesis(pts, m, e, apex, p: ArrowParams):
    """Mide la forma suponiendo que 'apex' es el vértice. None si es imposible."""
    B = np.column_stack([e, apex - m])
    if abs(np.linalg.det(B)) < 1e-6:
        return None
    ab = np.linalg.solve(B, (pts - m).T).T
    a, b = ab[:, 0], ab[:, 1]
    b_tail = float(np.percentile(b, p.tail_percentile))
    if b_tail > -0.2:                       # no hay cuerpo detrás de la punta
        return None
    # alas: franja de la punta cerca de su base (no sobre la base misma, que
    # comparte recta con d1 d2 y es ambigua al rasterizar)
    in_head = (b > HEAD_BAND[0]) & (b < HEAD_BAND[1])
    # cuerpo: franja central entre la base de la punta (b = 0) y la cola
    # (b = b_tail < 0); se dejan afuera los dos extremos
    in_body = (b > 0.8 * b_tail) & (b < 0.2 * b_tail)
    if in_head.sum() < 3 or in_body.sum() < 3:
        return None
    wing = float(np.ptp(a[in_head]) / 2.0)
    wing_center = float((a[in_head].max() + a[in_head].min()) / 2.0)
    body = float(np.ptp(a[in_body]) / 2.0)
    body_center = float((a[in_body].max() + a[in_body].min()) / 2.0)
    offset = max(abs(wing_center) / max(wing, 1e-6), abs(body_center) / max(body, 1e-6))
    # error relativo a la flecha ideal (alas ~wing_ideal en esta franja, cuerpo 1)
    wi = wing_ideal(p)
    score = abs(wing - wi) / wi + abs(body - 1.0) + offset
    return {'b_tail': b_tail, 'wing': wing, 'body': body, 'offset': offset, 'score': score,
            'e': e}


HEAD_FIT = (0.12, 0.65)                # tramo de los bordes de la punta que se ajusta
HEAD_EVAL = 0.2                        # altura (fracción base -> vértice) de los puntos


def _head_keypoints(pts, m, e, apex):
    """
    Vértice virtual y dos puntos de los bordes de la punta, para medir distancia.

    Las esquinas de la punta (vértice y puntas de las alas) son lo que más
    redondean la apertura morfológica, el blur y el JPEG: medir entre esquinas
    achica la punta 2-4 px y la flecha parece hasta ~6 % más lejos. Los bordes
    rectos, en cambio, se corren poco. En coordenadas (a, b) de la flecha (a a lo
    largo de la base en unidades de e, b de la base al vértice) cada borde es una
    recta a = alfa + beta b, también con la vista oblicua (una afinidad conserva
    rectas). Se ajusta cada una con los puntos del contorno en el tramo central
    de la punta, se cortan (vértice virtual, sin redondeo) y se evalúan a la
    altura HEAD_EVAL del vértice: ahí el ancho real es head_width (1 - HEAD_EVAL)
    y la distancia al vértice head_len (1 - HEAD_EVAL).
    """
    A = apex - m
    B = np.column_stack([e, A])
    if abs(np.linalg.det(B)) < 1e-6:
        return None
    ab = np.linalg.solve(B, (pts - m).T).T
    a, b = ab[:, 0], ab[:, 1]
    band = (b > HEAD_FIT[0]) & (b < HEAD_FIT[1])
    lines = []
    for sel in (band & (a < 0), band & (a > 0)):
        if sel.sum() < 4 or np.ptp(b[sel]) < 0.1:
            return None
        beta, alpha = np.polyfit(b[sel], a[sel], 1)
        lines.append((alpha, beta))
    (al, bl), (ar, br) = lines
    if abs(bl - br) < 1e-6:
        return None
    b_apex = (ar - al) / (bl - br)               # donde se cortan los dos bordes
    if not 0.5 < b_apex < 2.0:
        return None
    a_apex = al + bl * b_apex
    b0 = HEAD_EVAL * b_apex

    def img(ax, bx):
        p = m + ax * e + bx * A
        return (float(p[0]), float(p[1]))
    return img(a_apex, b_apex), img(al + bl * b0, b0), img(ar + br * b0, b0)


def _base_vector(pts, span1, span2, m0, u, c1, c2):
    """
    Medio ancho de cuerpo e, con la dirección de la recta base bien estimada.

    La dirección c1 -> c2 sale de dos esquinas separadas solo por el ancho del
    cuerpo (10 mm, ~10 px): un píxel de error la gira ~6 grados. Con alas
    anchas (70 mm) ese giro mete las puntas de las alas en la franja del cuerpo
    y la flecha se descarta. Las puntas de las alas están sobre la misma recta
    que la base (también ante una afinidad) y separadas 7 veces más: dan la
    dirección con un error 7 veces menor. Cada punta es el extremo del tramo
    del defecto más avanzado hacia el vértice (el otro extremo es la cola).
    """
    tips = []
    for idx in (span1, span2):
        ends = pts[[idx[0], idx[-1]]]
        tips.append(ends[np.argmax((ends - m0) @ u)])
    d = tips[1] - tips[0]
    n = np.linalg.norm(d)
    if n < 1e-6:
        return None
    d = d / n
    w = float((c2 - c1) @ d)
    if w < 0:
        d, w = -d, -w
    if w < 1e-6:
        return None
    return d * (w / 2.0)


def _axis_apex(pts, m, e, apex0, iters=2):
    """
    Vértice "virtual" sobre el eje del cuerpo.

    Con puntas cortas o romas (JPEG, blur) el vértice rasterizado son varios
    píxeles planos: elegir uno u otro inclina el eje varios grados, y en
    coordenadas oblicuas esa inclinación se vuelve un corte (shear) que, 100 mm
    más atrás, ensancha y descentra el cuerpo. El eje se estima mejor con el
    cuerpo: el centroide de sus dos lados está sobre el eje (es simétrico, y lo
    sigue siendo ante una afinidad). El vértice se ubica sobre ese eje, a la
    distancia de la recta d1 d2 del punto más alejado de la punta.
    """
    nn = np.array([-e[1], e[0]])
    nn = nn / np.linalg.norm(nn)
    if (apex0 - m) @ nn < 0:
        nn = -nn                            # normal hacia el lado de la punta
    dist = (pts - m) @ nn
    hmax = float(dist.max())
    if hmax <= 1e-6:
        return None
    apex = apex0
    for _ in range(iters):
        B = np.column_stack([e, apex - m])
        if abs(np.linalg.det(B)) < 1e-6:
            return None
        b = np.linalg.solve(B, (pts - m).T).T[:, 1]
        b_tail = float(b.min())
        if b_tail > -0.2:
            return apex                     # sin cuerpo: lo rechaza _hypothesis
        body = (b > 0.8 * b_tail) & (b < 0.2 * b_tail)
        if body.sum() < 6:
            return apex
        axis = m - pts[body].mean(axis=0)   # del centro del cuerpo hacia la punta
        along = axis @ nn
        if along <= 1e-6:
            return None
        apex = m + axis * (hmax / along)
    return apex


def analyze_arrow_contour(cnt: np.ndarray, p: ArrowParams) -> Optional[ArrowShape]:
    """Analiza un contorno (salida de findContours, CHAIN_APPROX_NONE)."""
    corners = _two_inner_corners(cnt, p)
    if corners is None:
        return None
    (d1, span1), (d2, span2) = corners
    m0 = 0.5 * (d1 + d2)
    e0 = 0.5 * (d2 - d1)                    # medio ancho de cuerpo, a lo largo de la base
    if 2.0 * np.linalg.norm(e0) < p.min_body_px:
        return None                         # demasiado lejos: la fracción sería ruido
    pts = cnt.reshape(-1, 2).astype(np.float64)

    # Dos hipótesis: el vértice está de un lado u otro de la recta d1 d2.
    # En cada lado, el candidato a vértice es el punto más lejano de esa recta.
    # Se queda la hipótesis cuya forma se parece más a una flecha: con la
    # hipótesis equivocada, la "franja de alas" cae sobre el cuerpo (ancho 1,
    # no ~7) y el "vértice" es una esquina de la cola (descentrado).
    n0 = np.array([-e0[1], e0[0]])
    side0 = (pts - m0) @ n0
    best = None
    for sign in (1.0, -1.0):
        sel = side0 * sign > 0
        if sel.sum() < 3:
            continue
        apex0 = pts[sel][np.argmax(np.abs(side0[sel]))]
        u = apex0 - m0
        if np.linalg.norm(u) < 1e-6:
            continue
        u = u / np.linalg.norm(u)
        # esquinas refinadas con el eje de esta hipótesis, y vértice recalculado
        c1 = _refine_corner(pts, span1, m0, u)
        c2 = _refine_corner(pts, span2, m0, u)
        m = 0.5 * (c1 + c2)
        e = _base_vector(pts, span1, span2, m0, u, c1, c2)
        if e is None or 2.0 * np.linalg.norm(e) < p.min_body_px:
            continue
        apex = _axis_apex(pts, m, e, apex0)
        if apex is None:
            continue
        h = _hypothesis(pts, m, e, apex, p)
        if h is not None and (best is None or h['score'] < best[0]['score']):
            best = (h, apex, m)
    if best is None:
        return None
    h, apex, m = best
    if not (p.min_wing_ratio <= h['wing'] <= p.max_wing_ratio):
        return None
    if h['body'] > p.max_body_ratio or h['offset'] > p.max_apex_offset:
        return None

    tip_frac = 1.0 / (1.0 - h['b_tail'])
    if p.use_length_class:
        k, conf = classify_fraction(tip_frac, p)
    else:
        k, conf = LENGTH_UNKNOWN, 1.0
    ax = apex - m
    angle = math.atan2(-ax[1], ax[0])       # v de la imagen crece hacia abajo
    shape = ArrowShape(angle=angle, tip_fraction=tip_frac, length_class=k,
                       class_conf=conf, wing_ratio=h['wing'], apex_offset=h['offset'],
                       apex=(float(apex[0]), float(apex[1])),
                       base_mid=(float(m[0]), float(m[1])))
    kp = _head_keypoints(pts, m, h['e'], apex)
    if kp is not None:
        shape.head_apex, shape.head_left, shape.head_right = kp
        shape.head_frac, shape.head_ok = HEAD_EVAL, True
    return shape


def detect_arrows(hsv: np.ndarray, colors: List[ColorClass],
                  p: ArrowParams) -> List[ArrowCandidate]:
    out: List[ArrowCandidate] = []
    for cc in colors:
        mask = clean_mask(cc.mask(hsv), p.open_px, p.close_px)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < p.min_area_px or area > p.max_area_px:
                continue
            hull_area = cv2.contourArea(cv2.convexHull(cnt))
            solidity = area / hull_area if hull_area > 0 else 0.0
            if not (p.min_solidity <= solidity <= p.max_solidity):
                continue
            shape = analyze_arrow_contour(cnt, p)
            if shape is None:
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            shape_score = float(np.clip(1.0 - shape.apex_offset / p.max_apex_offset, 0, 1))
            conf = shape.class_conf * (0.6 + 0.4 * shape_score)
            out.append(ArrowCandidate(cc.name, cc.color_id, direction_from_angle(shape.angle),
                                      shape, x, y, w, h, solidity, float(conf)))
    return out
