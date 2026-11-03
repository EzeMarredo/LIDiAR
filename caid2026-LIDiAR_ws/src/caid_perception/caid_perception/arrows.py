r"""
Detector de flechas: color + geometría invariante afín.

Geometría oficial (mm): punta 70 de ancho x 50 de largo, cuerpo 10 de ancho,
largo de cuerpo L = 30 / 60 / 100 según la clase.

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

from dataclasses import dataclass
import math
from typing import List, Optional, Tuple

from caid_perception.colors import clean_mask, ColorClass
import cv2
import numpy as np

# ArrowDetection.*
FORWARD, LEFT, RIGHT, BACK, UNKNOWN = 0, 1, 2, 3, 255

LENGTH_UNKNOWN = 0                     # ArrowDetection.LENGTH_UNKNOWN
TIP_LEN_MM = 50.0
BODY_LEN_MM = {1: 30.0, 2: 60.0, 3: 100.0}
TIP_FRACTION = {k: TIP_LEN_MM / (TIP_LEN_MM + v) for k, v in BODY_LEN_MM.items()}
WING_RATIO = 70.0 / 10.0
WING_IN_BAND = 0.92 * WING_RATIO       # ~6.4: ancho de alas medido en la franja b = 0.08-0.5


@dataclass
class ArrowParams:
    min_area_px: int = 120
    max_area_px: int = 120000
    min_solidity: float = 0.38           # ideal: lejos 0.48, normal 0.56, cerca 0.69
    max_solidity: float = 0.78
    min_defect_px: float = 1.5           # profundidad mínima de las esquinas internas
    min_defect_balance: float = 0.35     # profundidad menor / mayor (las dos esquinas ~iguales)
    min_wing_ratio: float = 3.5          # ideal ~6.4 en la franja medida (4.4-8.6 en los tests)
    max_wing_ratio: float = 10.5
    max_apex_offset: float = 0.75        # descentrado de alas/cuerpo respecto del eje (ideal 0;
    #                                      se mide en medios anchos de cuerpo: con 4-7 px de
    #                                      cuerpo un píxel de error ya da 0.3-0.5)
    min_body_px: float = 3.5             # ancho mínimo del cuerpo en la imagen (~1.4 m en VGA)
    max_body_ratio: float = 1.6          # ancho de la cola / ancho del cuerpo (ideal 1)
    tail_percentile: float = 2.0         # robustez a píxeles sueltos en el borde de la cola
    open_px: int = 3
    close_px: int = 5
    # El reglamento codifica "segmentos que siguen" en el largo del cuerpo
    # (30/60/100 mm). Con False el largo no se clasifica (LENGTH_UNKNOWN = 0) y NO
    # penaliza la confianza.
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


def classify_fraction(f: float) -> Tuple[int, float]:
    """
    Vecino más cercano entre las tres fracciones ideales.

    La confianza es 1 sobre el valor ideal y 0 sobre la frontera con la clase
    vecina más próxima (punto medio entre las dos fracciones).
    """
    k, fc = min(TIP_FRACTION.items(), key=lambda kv: abs(kv[1] - f))
    half_gap = min(abs(fc - v) for kk, v in TIP_FRACTION.items() if kk != k) / 2.0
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
    return (pts[d_a[2]].astype(np.float64), pts[d_b[2]].astype(np.float64))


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
    in_head = (b > 0.08) & (b < 0.5)
    # cuerpo: franja entre la base de la punta (b = 0) y la cola (b = b_tail < 0),
    # lejos de la base: las alas son 7 veces más anchas que el cuerpo y unos pocos
    # píxeles de su borde (redondeo, perspectiva) arruinan la medida
    in_body = (b > 0.8 * b_tail) & (b < 0.5 * b_tail)
    if in_head.sum() < 3 or in_body.sum() < 3:
        return None
    wing = float(np.ptp(a[in_head]) / 2.0)
    wing_center = float((a[in_head].max() + a[in_head].min()) / 2.0)
    body = float(np.ptp(a[in_body]) / 2.0)
    body_center = float((a[in_body].max() + a[in_body].min()) / 2.0)
    offset = max(abs(wing_center) / max(wing, 1e-6), abs(body_center) / max(body, 1e-6))
    # error relativo a la flecha ideal (alas ~WING_IN_BAND en esta franja, cuerpo 1)
    score = abs(wing - WING_IN_BAND) / WING_IN_BAND + abs(body - 1.0) + offset
    return {'b_tail': b_tail, 'wing': wing, 'body': body, 'offset': offset, 'score': score}


def analyze_arrow_contour(cnt: np.ndarray, p: ArrowParams) -> Optional[ArrowShape]:
    """Analiza un contorno (salida de findContours, CHAIN_APPROX_NONE)."""
    corners = _two_inner_corners(cnt, p)
    if corners is None:
        return None
    d1, d2 = corners
    m = 0.5 * (d1 + d2)
    e = 0.5 * (d2 - d1)                     # medio ancho de cuerpo, a lo largo de la base
    if 2.0 * np.linalg.norm(e) < p.min_body_px:
        return None                         # demasiado lejos: la fracción sería ruido
    pts = cnt.reshape(-1, 2).astype(np.float64)

    # Dos hipótesis: el vértice está de un lado u otro de la recta d1 d2.
    # En cada lado, el candidato a vértice es el punto más lejano de esa recta.
    # Se queda la hipótesis cuya forma se parece más a una flecha: con la
    # hipótesis equivocada, la "franja de alas" cae sobre el cuerpo (ancho 1,
    # no 7) y el "vértice" es una esquina de la cola (descentrado).
    n = np.array([-e[1], e[0]])
    side = (pts - m) @ n
    best = None
    for sign in (1.0, -1.0):
        sel = side * sign > 0
        if sel.sum() < 3:
            continue
        apex = pts[sel][np.argmax(np.abs(side[sel]))]
        h = _hypothesis(pts, m, e, apex, p)
        if h is not None and (best is None or h['score'] < best[0]['score']):
            best = (h, apex)
    if best is None:
        return None
    h, apex = best
    if not (p.min_wing_ratio <= h['wing'] <= p.max_wing_ratio):
        return None
    if h['body'] > p.max_body_ratio or h['offset'] > p.max_apex_offset:
        return None

    tip_frac = 1.0 / (1.0 - h['b_tail'])
    if p.use_length_class:
        k, conf = classify_fraction(tip_frac)
    else:
        k, conf = LENGTH_UNKNOWN, 1.0
    ax = apex - m
    angle = math.atan2(-ax[1], ax[0])       # v de la imagen crece hacia abajo
    return ArrowShape(angle=angle, tip_fraction=tip_frac, length_class=k,
                      class_conf=conf, wing_ratio=h['wing'], apex_offset=h['offset'],
                      apex=(float(apex[0]), float(apex[1])),
                      base_mid=(float(m[0]), float(m[1])))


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
