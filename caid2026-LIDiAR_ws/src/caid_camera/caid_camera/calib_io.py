"""
Lectura del YAML de calibración (formato camera_info_manager).

Es el archivo que genera 'ros2 run caid_perception calibrate_camera' y
también el de 'ros2 run camera_calibration cameracalibrator'.
"""

from dataclasses import dataclass, field
from typing import List

import yaml


@dataclass
class Calibration:
    width: int = 0
    height: int = 0
    name: str = ''
    distortion_model: str = 'plumb_bob'
    K: List[float] = field(default_factory=lambda: [0.0] * 9)
    D: List[float] = field(default_factory=list)
    R: List[float] = field(default_factory=lambda: [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0])
    P: List[float] = field(default_factory=lambda: [0.0] * 12)

    @property
    def valid(self) -> bool:
        return self.K[0] > 0 and self.K[4] > 0


def load_calibration(path: str) -> Calibration:
    with open(path) as f:
        d = yaml.safe_load(f)
    c = Calibration()
    c.width = int(d['image_width'])
    c.height = int(d['image_height'])
    c.name = str(d.get('camera_name', ''))
    c.distortion_model = d.get('distortion_model', 'plumb_bob')
    c.K = [float(v) for v in d['camera_matrix']['data']]
    c.D = [float(v) for v in d['distortion_coefficients']['data']]
    if 'rectification_matrix' in d:
        c.R = [float(v) for v in d['rectification_matrix']['data']]
    if 'projection_matrix' in d:
        c.P = [float(v) for v in d['projection_matrix']['data']]
    if len(c.K) != 9 or len(c.R) != 9 or len(c.P) != 12:
        raise ValueError(f'{path}: matrices con tamaño incorrecto')
    return c


def scaled(c: Calibration, width: int, height: int) -> Calibration:
    """
    Adapta la calibración si la imagen llega con otra resolución.

    Cambiar la resolución del sensor escala f y c en la misma proporción
    (la distorsión, que está en coordenadas normalizadas, no cambia). Solo
    vale si se mantiene la relación de aspecto y el campo visual completo.
    """
    if c.width == width and c.height == height:
        return c
    sx, sy = width / float(c.width), height / float(c.height)
    K = list(c.K)
    K[0] *= sx
    K[2] *= sx
    K[4] *= sy
    K[5] *= sy
    P = list(c.P)
    P[0] *= sx
    P[2] *= sx
    P[5] *= sy
    P[6] *= sy
    return Calibration(width, height, c.name, c.distortion_model, K, list(c.D), list(c.R), P)
