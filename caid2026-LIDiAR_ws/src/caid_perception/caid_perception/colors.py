"""
Segmentación por color en HSV.

Convención de OpenCV para imágenes de 8 bits:
    H en [0, 180)  (el ángulo de matiz en grados, dividido por 2)
    S en [0, 255]
    V en [0, 255]

El rojo cruza H = 0, así que se describe con DOS intervalos de H que se unen.
Ningún umbral está fijo en el código: todos llegan por parámetros (YAML) y se
ajustan en la sede con ``hsv_tuner``.
"""

from dataclasses import dataclass, field
from typing import Dict, List, Sequence, Tuple

import cv2
import numpy as np

# Mismos valores que las constantes COLOR_* de caid_interfaces
COLOR_RED = 0
COLOR_GREEN = 1
COLOR_BLUE = 2
COLOR_OTHER = 3
COLOR_UNKNOWN = 255

COLOR_IDS = {'red': COLOR_RED, 'green': COLOR_GREEN, 'blue': COLOR_BLUE}
COLOR_NAMES = {v: k for k, v in COLOR_IDS.items()}

HsvInterval = Tuple[Tuple[int, int, int], Tuple[int, int, int]]


@dataclass
class ColorClass:
    """Un color objetivo = unión de uno o más intervalos HSV."""

    name: str
    intervals: List[HsvInterval] = field(default_factory=list)

    @property
    def color_id(self) -> int:
        return COLOR_IDS.get(self.name, COLOR_OTHER)

    def mask(self, hsv: np.ndarray) -> np.ndarray:
        """Máscara binaria (uint8 0/255) de los píxeles que caen en el color."""
        out = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in self.intervals:
            out |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
        return out


# Valores de partida razonables para papel / PLA mate bajo luz blanca.
# NO son la calibración final: se ajustan con hsv_tuner en la pista.
DEFAULT_COLORS: Dict[str, List[HsvInterval]] = {
    'red': [((0, 120, 70), (8, 255, 255)), ((172, 120, 70), (179, 255, 255))],
    'green': [((40, 80, 50), (85, 255, 255))],
    'blue': [((95, 120, 50), (130, 255, 255))],
}


def colors_from_flat(names: Sequence[str],
                     flat: Dict[str, Sequence[int]]) -> List[ColorClass]:
    """
    Construye la lista de colores a partir de parámetros ROS "planos".

    ROS 2 no admite listas de listas como parámetro, así que cada color se
    guarda como una lista de enteros de largo múltiplo de 6:
        [h_lo, s_lo, v_lo, h_hi, s_hi, v_hi,  (segundo intervalo...)]
    """
    out = []
    for name in names:
        vals = list(flat.get(name, []))
        if not vals:
            out.append(ColorClass(name, list(DEFAULT_COLORS.get(name, []))))
            continue
        if len(vals) % 6 != 0:
            raise ValueError(f'color {name}: hacen falta grupos de 6 enteros, hay {len(vals)}')
        intervals = []
        for i in range(0, len(vals), 6):
            lo = tuple(int(v) for v in vals[i:i + 3])
            hi = tuple(int(v) for v in vals[i + 3:i + 6])
            intervals.append((lo, hi))
        out.append(ColorClass(name, intervals))
    return out


def flatten(intervals: List[HsvInterval]) -> List[int]:
    """Inversa de colors_from_flat para un color (útil para guardar el YAML)."""
    flat: List[int] = []
    for lo, hi in intervals:
        flat.extend(int(v) for v in lo)
        flat.extend(int(v) for v in hi)
    return flat


def clean_mask(mask: np.ndarray, open_px: int = 3, close_px: int = 5) -> np.ndarray:
    """
    Apertura (borra puntitos) y luego cierre (rellena huecos chicos).

    El orden importa: abrir primero elimina el ruido de sal antes de que el
    cierre lo "pegue" a los objetos reales.
    """
    if open_px > 1:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (open_px, open_px))
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, k)
    if close_px > 1:
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (close_px, close_px))
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, k)
    return mask
