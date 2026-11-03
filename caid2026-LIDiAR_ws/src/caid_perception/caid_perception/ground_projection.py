"""
Proyección de un píxel al plano del piso (intersección rayo-plano).

Modelo pinhole con distorsión:
    1. (u, v) distorsionado  --undistortPoints-->  (x_n, y_n) normalizado
    2. rayo en el frame óptico:   d_c = [x_n, y_n, 1]
    3. rayo en el frame del piso: d_g = R_gc d_c,  origen c = t_gc
    4. punto del rayo a altura z0: p = c + lambda d_g,  lambda = (z0 - c_z) / d_z

Frames: el frame del piso ("ground") tiene z = 0 sobre el suelo (base_footprint
en nuestro URDF). El frame óptico es el de OpenCV: z hacia adelante,
x a la derecha, y hacia abajo (camera_optical_frame en el URDF).

Este módulo no depende de ROS: recibe K, D y la transformación como arrays,
así se puede testear con pytest.
"""

from dataclasses import dataclass
import math
from typing import Optional, Tuple

import cv2
import numpy as np


@dataclass
class GroundProjector:
    """Proyecta píxeles al piso dada la calibración y la pose de la cámara."""

    K: np.ndarray                 # 3x3
    D: np.ndarray                 # (k1, k2, p1, p2, k3) u otro largo que acepte OpenCV
    R_gc: np.ndarray              # 3x3, rotación cámara(óptico) -> piso
    t_gc: np.ndarray              # 3,   posición de la cámara en el frame del piso
    min_depression_deg: float = 3.0   # rayos casi horizontales no son confiables
    max_range: float = 2.5            # m

    def ray(self, u: float, v: float) -> np.ndarray:
        """Dirección (no unitaria) del rayo del píxel, en el frame del piso."""
        pts = np.array([[[u, v]]], np.float64)
        xn, yn = cv2.undistortPoints(pts, self.K, self.D).reshape(2)
        return self.R_gc @ np.array([xn, yn, 1.0])

    def project(self, u: float, v: float, z0: float = 0.0) -> Optional[np.ndarray]:
        """
        Punto (x, y, z0) del piso que ve el píxel, o None si no es confiable.

        Se rechaza si el rayo no baja (mira al horizonte o arriba), si baja
        demasiado poco (el error crece como d^2 / h, ver marco teórico) o si
        el punto queda más lejos que max_range.
        """
        d = self.ray(u, v)
        c = self.t_gc
        horiz = float(np.hypot(d[0], d[1]))
        depression = np.degrees(np.arctan2(-d[2], horiz))
        if depression < self.min_depression_deg:
            return None
        lam = (z0 - c[2]) / d[2]
        if lam <= 0:
            return None
        p = c + lam * d
        if np.hypot(p[0] - c[0], p[1] - c[1]) > self.max_range:
            return None
        return p

    def nearest_visible(self, width: int, height: int) -> Optional[float]:
        """
        Distancia horizontal (m) al punto de piso más cercano que ve la cámara.

        Es el centro de la última fila de la imagen. Todo lo que esté más cerca
        cae en la zona ciega: si la pinza agarra ahí, el último tramo de la
        aproximación se hace a ciegas con odometría.
        """
        p = self.project(width / 2.0, height - 1.0)
        return None if p is None else float(np.hypot(p[0], p[1]))

    def cube_center(self, u_bottom: float, v_bottom: float,
                    cube_size: float = 0.02) -> Optional[np.ndarray]:
        """
        Centro de un cubo a partir del punto medio de su borde inferior.

        El borde inferior visible es la arista delantera que toca el piso.
        El centro está media arista más atrás, en la dirección horizontal
        cámara -> punto, y a media altura.
        """
        p = self.project(u_bottom, v_bottom, 0.0)
        if p is None:
            return None
        horiz = p[:2] - self.t_gc[:2]
        n = np.linalg.norm(horiz)
        if n < 1e-6:
            return None
        center = p.copy()
        center[:2] += 0.5 * cube_size * horiz / n
        center[2] = 0.5 * cube_size
        return center

    def metric_width(self, u_left: float, u_right: float, v: float,
                     z0: float = 0.0) -> Optional[float]:
        """Ancho real (m) de un segmento horizontal de la imagen apoyado en z0."""
        a = self.project(u_left, v, z0)
        b = self.project(u_right, v, z0)
        if a is None or b is None:
            return None
        return float(np.linalg.norm(a[:2] - b[:2]))

    def from_vertical_size(self, u: float, v_top: float, v_bot: float,
                           size: float = 0.02) -> Optional[np.ndarray]:
        """
        Centro 3D de un objeto de altura conocida, sin suponer en qué plano está.

        Para cubos sobre una plataforma a la altura de la cámara la intersección
        rayo-plano no sirve: el rayo es casi horizontal y el error crece como
        (h^2 + d^2) / h con h -> 0. En cambio, la altura aparente de una arista
        vertical de largo conocido S fija la distancia (pinhole: h_px ~ f S / Z).

        Modelo: cubo de lado S con una cara hacia la cámara. Su silueta en una
        columna va de la arista inferior a la superior más alejadas en la imagen,
        entre las cuatro aristas horizontales (cercana/lejana x arriba/abajo).
        Con la cámara a la altura del cubo se ven solo las cercanas (cara frontal,
        a Z - S/2); si la cámara está más alta se suma la cara superior, más baja
        la inferior. Usar un solo segmento vertical en el centro daría un sesgo
        de S/2 (~1 cm) y, con 3 cm de desnivel, ~10 % más.

        Se busca, sobre el rayo del centro del blob, el centro P cuya silueta
        modelada tenga la altura medida. Proyectar el modelo (en vez de usar
        Z = f S / h_px) vale con la cámara inclinada y con distorsión. La altura
        proyectada decrece monótonamente con la distancia: bisección.
        """
        h_meas = float(v_bot - v_top)
        if h_meas <= 0.5:
            return None
        d = self.ray(u, 0.5 * (v_top + v_bot))
        d = d / np.linalg.norm(d)
        R_cg = self.R_gc.T
        a = 0.5 * size
        z = np.array([0.0, 0.0, a])

        def proj_height(lam: float) -> float:
            P = self.t_gc + lam * d
            hz = self.t_gc[:2] - P[:2]
            n = np.linalg.norm(hz)
            toward = np.array([hz[0] / n, hz[1] / n, 0.0]) * a if n > 1e-9 else np.zeros(3)
            pts = np.stack([P + toward + z, P + toward - z, P - toward + z, P - toward - z])
            pc = (R_cg @ (pts - self.t_gc).T).T
            if np.any(pc[:, 2] <= 1e-6):
                return float('inf')
            uv, _ = cv2.projectPoints(pc.reshape(-1, 1, 3), np.zeros(3), np.zeros(3),
                                      self.K, self.D)
            vv = uv.reshape(-1, 2)[:, 1]
            return float(vv.max() - vv.min())

        lo, hi = 0.03, self.max_range
        if proj_height(hi) > h_meas:
            return None                        # más chico que un cubo a max_range
        if proj_height(lo) < h_meas:
            return None                        # más grande que un cubo pegado a la cámara
        for _ in range(50):
            mid = 0.5 * (lo + hi)
            if proj_height(mid) > h_meas:
                lo = mid
            else:
                hi = mid
        return self.t_gc + 0.5 * (lo + hi) * d

    def _tan_elevation(self, u: float, v: float) -> Tuple[float, np.ndarray]:
        d = self.ray(u, v)
        horiz = float(np.hypot(d[0], d[1]))
        return float(d[2]) / max(horiz, 1e-9), d

    def from_arrow_head(self, apex, left, right, width: float,
                        length: float) -> Optional[np.ndarray]:
        """
        Centro 3D de la punta de una flecha pegada en una pared vertical.

        apex, left, right: píxeles del vértice y de dos puntos de los bordes de la
        punta a la misma altura (ArrowShape.head_*). width: distancia real entre
        left y right; length: del punto medio de left-right al vértice (m).

        Mismo principio que from_vertical_size: solo se usan medidas VERTICALES,
        porque la pared puede verse oblicua (incidencia de hasta ~40 grados en el
        plano horizontal) y eso achica las medidas horizontales en cos(incidencia)
        pero no las verticales.

        Un punto de la pared a distancia horizontal D de la cámara está a una
        altura relativa D tan(beta), con beta la elevación de su rayo (sale de la
        calibración y de la pose de la cámara: vale con la cámara inclinada). Dos
        puntos de la misma flecha están a casi la misma D, así que su diferencia de
        altura es D (tan b1 - tan b2) = D delta.

        Los dos segmentos (left-right, a lo ancho, y medio-vértice, a lo largo del
        eje) son perpendiculares. Si el eje forma un ángulo psi con la horizontal
        (flecha girada en la pared), sus componentes verticales son
        width cos(psi) y length sin(psi):
            (D delta_ancho / width)^2 + (D delta_eje / length)^2 = 1
            =>  D = 1 / sqrt((delta_ancho / width)^2 + (delta_eje / length)^2)
        No hace falta conocer psi: una flecha izquierda/derecha mide por el ancho,
        una arriba/abajo por el eje, una girada combina los dos. Tampoco hace falta
        el largo del cuerpo, que es lo único que cambia entre flechas.
        """
        mid = (0.5 * (left[0] + right[0]), 0.5 * (left[1] + right[1]))
        ta, _ = self._tan_elevation(*apex)
        tm, _ = self._tan_elevation(*mid)
        tl, _ = self._tan_elevation(*left)
        tr, _ = self._tan_elevation(*right)
        k = math.hypot((tl - tr) / width, (ta - tm) / length)
        if k < 1e-9:
            return None
        dist = 1.0 / k
        if dist > self.max_range:
            return None
        cu = (apex[0] + left[0] + right[0]) / 3.0      # ~baricentro de la punta
        cv = (apex[1] + left[1] + right[1]) / 3.0
        _, d = self._tan_elevation(cu, cv)
        horiz = float(np.hypot(d[0], d[1]))
        if horiz < 1e-9:
            return None
        return self.t_gc + d * (dist / horiz)


def quat_to_rot(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Cuaternión (x, y, z, w) -> matriz de rotación 3x3."""
    n = qx * qx + qy * qy + qz * qz + qw * qw
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    xx, yy, zz = qx * qx * s, qy * qy * s, qz * qz * s
    xy, xz, yz = qx * qy * s, qx * qz * s, qy * qz * s
    wx, wy, wz = qw * qx * s, qw * qy * s, qw * qz * s
    return np.array([
        [1 - (yy + zz), xy - wz, xz + wy],
        [xy + wz, 1 - (xx + zz), yz - wx],
        [xz - wy, yz + wx, 1 - (xx + yy)],
    ])


def camera_pose_from_urdf(cam_x: float, cam_z: float, pitch: float,
                          base_height: float = 0.0) -> Tuple[np.ndarray, np.ndarray]:
    """
    Pose del frame óptico respecto del piso, con los mismos números del URDF.

    Sirve para tests y para usar el proyector antes de tener TF andando.
    camera_link: x adelante, y izquierda, z arriba, rotado 'pitch' en y
    (pitch > 0 mira hacia abajo). camera_optical_frame = camera_link rotado
    rpy(-pi/2, 0, -pi/2).
    """
    cp, sp = np.cos(pitch), np.sin(pitch)
    R_link = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    # columnas = ejes ópticos (x der, y abajo, z adelante) en coords de camera_link
    R_opt = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
    R_gc = R_link @ R_opt
    t_gc = np.array([cam_x, 0.0, base_height + cam_z])
    return R_gc, t_gc
