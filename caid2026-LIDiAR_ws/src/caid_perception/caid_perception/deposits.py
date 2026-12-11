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
