"""
Detector de cubos de 20 mm por color + geometría.

Para cada componente conexa de la máscara de un color se miden:
    - área (px) y bounding box
    - solidez = área / área de la envolvente convexa  (cuadrado ~ 1, flecha ~ 0.7-0.8)
    - relación de aspecto del bounding box
    - posición 3D, según 'ranging':
        'size'   (por defecto): por la altura aparente de la arista vertical
                 de 20 mm. Sirve con el cubo a cualquier altura, en particular
                 sobre la plataforma a la altura de la cámara (pista real, 29/10).
        'ground': intersección del rayo con el piso + validación por ancho
                 métrico (cubo apoyado en el piso, cámara mirando hacia abajo).

La confianza combina qué tan bien pasa cada prueba, no es una probabilidad
calibrada: sirve para ordenar y para que el consumidor ponga un umbral.
"""

from dataclasses import dataclass
from typing import List, Optional

from caid_perception.colors import clean_mask, ColorClass
from caid_perception.ground_projection import GroundProjector
import cv2
import numpy as np


@dataclass
class CubeParams:
    min_area_px: int = 25            # ~5x5 px: un cubo a ~1.5 m en VGA
    max_area_px: int = 60000         # cubo sobre plataforma a ~8 cm de la cámara: ~190x190 px
    min_solidity: float = 0.85
    min_aspect: float = 0.5          # alto/ancho del bbox (cara superior + frontal)
    max_aspect: float = 2.0
    cube_size: float = 0.02          # m
    metric_tol: float = 0.6          # acepta ancho en [size*(1-tol), size*(1+tol)]
    horizon_margin_px: int = 0       # descarta blobs por encima de esta fila (0 = no)
    ranging: str = 'size'            # 'size' | 'ground' (ver docstring del módulo)
    # Altura (m, frame del piso) de la cara SUPERIOR de la plataforma. Si es >= 0,
    # se descartan los blobs cuyo centro 3D no esté a platform_height + size/2.
    platform_height: float = -1.0
    platform_tol: float = 0.03
    border_px: int = 2               # 'size': un blob cortado por el borde mide mal
    open_px: int = 3
    close_px: int = 5


@dataclass
class CubeCandidate:
    color: str
    color_id: int
    u: int
    v: int
    w: int
    h: int
    area: float
    solidity: float
    confidence: float
    position: Optional[np.ndarray] = None    # centro del cubo, frame del piso

    @property
    def center_px(self):
        return (self.u + self.w / 2.0, self.v + self.h / 2.0)


def _score(value: float, good: float, bad: float) -> float:
    """Rampa lineal: 1 en 'good', 0 en 'bad'."""
    if good == bad:
        return 1.0
    return float(np.clip((value - bad) / (good - bad), 0.0, 1.0))


def detect_cubes(hsv: np.ndarray, colors: List[ColorClass], p: CubeParams,
                 projector: Optional[GroundProjector] = None) -> List[CubeCandidate]:
    out: List[CubeCandidate] = []
    for cc in colors:
        mask = clean_mask(cc.mask(hsv), p.open_px, p.close_px)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < p.min_area_px or area > p.max_area_px:
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            if p.horizon_margin_px and y + h < p.horizon_margin_px:
                continue
            aspect = h / float(w)
            if not (p.min_aspect <= aspect <= p.max_aspect):
                continue
            hull_area = cv2.contourArea(cv2.convexHull(cnt))
            solidity = area / hull_area if hull_area > 0 else 0.0
            if solidity < p.min_solidity:
                continue

            conf = _score(solidity, 0.95, p.min_solidity)
            position = None
            if projector is not None and p.ranging == 'size':
                H, W = mask.shape
                cut = (x <= p.border_px or y <= p.border_px or
                       x + w >= W - p.border_px or y + h >= H - p.border_px)
                # altura aparente = mediana de la altura de cada columna del blob. Con
                # el cubo girado se ven dos caras, pero todas sus aristas verticales
                # miden lo mismo: la mediana no depende del giro (el ancho sí, hasta x1.41)
                patch = np.zeros((h, w), np.uint8)
                cv2.drawContours(patch, [cnt - np.array([x, y])], -1, 255, -1)
                cols = np.count_nonzero(patch, axis=0)
                h_px = float(np.median(cols[cols > 0]))
                v_mid = y + h / 2.0
                # cortado por el borde: la altura medida no es la real. Se publica igual
                # (sin posición): lo usa manipulation para verificar el cubo en la pinza
                position = None if cut else projector.from_vertical_size(
                    x + w / 2.0, v_mid - h_px / 2.0, v_mid + h_px / 2.0, p.cube_size)
                if p.platform_height >= 0.0:
                    if position is None and not cut:
                        # entero pero sin distancia posible (más chico que un cubo a
                        # max_range): una mancha lejana o ruido de color, no un cubo
                        continue
                    z_exp = p.platform_height + 0.5 * p.cube_size
                    if position is not None and abs(position[2] - z_exp) > p.platform_tol:
                        continue             # algo del mismo color fuera de la plataforma
            elif projector is not None:
                u_mid = x + w / 2.0
                v_bot = float(y + h)
                position = projector.cube_center(u_mid, v_bot, p.cube_size)
                width_m = projector.metric_width(float(x), float(x + w), v_bot)
                if width_m is not None:
                    lo = p.cube_size * (1 - p.metric_tol)
                    hi = p.cube_size * (1 + p.metric_tol)
                    if not (lo <= width_m <= hi):
                        # tamaño físico imposible para un cubo: es otra cosa
                        continue
                    err = abs(width_m - p.cube_size) / (p.metric_tol * p.cube_size)
                    conf *= 1.0 - 0.5 * float(np.clip(err, 0, 1))
            out.append(CubeCandidate(cc.name, cc.color_id, x, y, w, h, area,
                                     solidity, float(conf), position))
    return out


def pick_target(cands: List[CubeCandidate], color_id: Optional[int]) -> Optional[CubeCandidate]:
    """
    El objetivo: del color pedido (o cualquiera), el más cercano.

    'Más cercano' = menor distancia proyectada si la hay; si no, el de
    borde inferior más abajo en la imagen (en una cámara que mira al piso,
    más abajo = más cerca).
    """
    pool = [c for c in cands if color_id is None or c.color_id == color_id]
    if not pool:
        return None

    def key(c: CubeCandidate):
        if c.position is not None:
            return (0, float(np.hypot(c.position[0], c.position[1])))
        return (1, -(c.v + c.h))
    return min(pool, key=key)
